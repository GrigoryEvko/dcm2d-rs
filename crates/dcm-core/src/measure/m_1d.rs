//! `DCM2_m_1d` (0xb23d60): the one-dimensional measure of a bond, and its callees for points and lines.
//!
//! `DCM2_dm_distance` (0x395570) uses this measure for the root 0 with no help point, and for two lines. The
//! measure reads the aliases of the two geometries (slot 3): a point and a circle have the alias 0, a line has the
//! alias 1, and the curves have the alias 3. Thus a point and a circle give the distance of the centres.

use d3u::geom::Vec2;

use crate::construct::bond::{BondData, BondGlobals};
use crate::construct::geometry::BondGeometry;
use crate::model::dimension::DimensionData;
use crate::model::kinds::GeometryKind;

/// Stop at the entry of a measure of a curve: these measures read the help parameters of the curves (task B.3).
fn curve_measure(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of DCM2_m_1d comes with task B.3")
}

/// Return `true` if `DCM2_dm_distance(&m, g1, g2, data, root, …)` (0x395570, the decompiled line 50) measures with
/// `DCM2_m_1d`: the root 0 with no help point (`n_help_points` is 0), or two lines (the type +24 is 1). O(1).
#[must_use]
pub fn takes_m_1d(g1: &BondGeometry, g2: &BondGeometry, data: &DimensionData, root: i32) -> bool {
    let lines = g1.kind == GeometryKind::LINE && g2.kind == GeometryKind::LINE;
    (root == 0 && data.help_points == [false, false]) || lines
}

/// The path of `DCM2_dm_distance` (0x395570) for [`takes_m_1d`]: the bond `DCM2_bond_data(g1, g2, data +32, 0.0)`
/// (0x2bb7c0) with the root argument +44 = `root`, then [`m_1d`]. The result is the flag of `DCM2_m_1d` and
/// `meas()`. O(1).
///
/// The end at `data +32` is the first end. A caller with help points (a8 and a9 are not null) also calls
/// `DCM2_dm_best_dimension_points` after a success. The callers of this function give null help points.
#[must_use]
pub fn dm_distance_m_1d(
    g1: &BondGeometry,
    g2: &BondGeometry,
    data: &DimensionData,
    root: i32,
    globals: BondGlobals,
) -> (bool, f64) {
    let bond = BondData::with_root(Some(*g1), Some(*g2), Some(*data), true, root, 0.0, globals);
    m_1d(&bond)
}

/// The outputs of a measure: `DCM2_m_info` (0xb23f10). Each field is `None` until the measure writes it (the bits 1, 2,
/// and 4 of the word +0).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct MInfo {
    /// The measured value (+8, `set_meas`, 0xb23f30)
    pub meas: Option<f64>,
    /// The direction of the measure (+16, `set_pos_dir`, 0xb23f60)
    pub pos_dir: Option<Vec2>,
    /// The parameter of the first geometry (+32, `set_t1`, 0xb23fc0)
    pub t1: Option<f64>,
}

impl MInfo {
    /// `DCM2_m_info::meas()` (0xb23f50): the value, or 0.0 if the measure did not write it. O(1).
    #[must_use]
    pub fn meas(&self) -> f64 {
        self.meas.unwrap_or(0.0)
    }

    /// `DCM2_m_info::pos_dir()` (0xb23f80): the direction, or (0, 0) if the measure did not write it. O(1).
    #[must_use]
    pub fn pos_dir(&self) -> Vec2 {
        self.pos_dir.unwrap_or(Vec2::ZERO)
    }

    /// `DCM2_m_info::t1()` (0xb23fe0): the parameter, or 0.0 if the measure did not write it. O(1).
    #[must_use]
    pub fn t1(&self) -> f64 {
        self.t1.unwrap_or(0.0)
    }
}

/// `DCM2_m_1d(bond, info)` (0xb23d60) for a caller that keeps no write of the measure. The result is the flag of the
/// function and `DCM2_m_info::meas()` (0xb23f50). O(1), plus the measure.
///
/// # Panics
///
/// For the panics of [`m_1d_info`], and if the measure writes a help parameter into the dimension data of the bond
/// (`DCM2_dm_set_help_parameter` of `DCM2_m_pa_p`): the original writes it into the data of its caller (task G.7).
#[must_use]
pub fn m_1d(bond: &BondData) -> (bool, f64) {
    let mut copy = *bond;
    let (ok, info) = m_1d_info(&mut copy);
    assert!(
        copy.dimension == bond.dimension,
        "the help parameter that DCM2_m_1d (0xb23d60) writes into the dimension data of its caller comes with task G.7"
    );
    (ok, info.meas())
}

/// `DCM2_m_1d(bond, info)` (0xb23d60). The result is the flag of the function and the info. O(1), plus the measure.
///
/// The case is `+144 + 8·gm_alias_f` as an unsigned value: 0 gives `|gm_value − gm_value_f|`, 1 gives
/// `DCM2_m_l_p`, 3 gives [`m_pa_p`], 8 gives `DCM2_m_p_l`, 9 gives `DCM2_m_l_l_d`, and 0x18 gives `DCM2_m_p_pa`.
/// Each other case (an end with the alias 2 or a type that is not an alias) gives the flag `false` and an empty info.
/// [`m_pa_p`] writes the direction and t1 of the info. `DCM2_m_p_pa` (0x789720) also writes a direction and t2 (+40),
/// but the port keeps only its value, because no caller of the port reads them.
///
/// # Panics
///
/// For the other cases with the alias 3: `DCM2_m_pa_l` (0x78b240), `DCM2_m_l_pa` (0x78a950), and `DCM2_m_pa_pa`
/// (0x78b4a0) come with task B.3. Also for the panics of `DCM2_m_p_pa` and [`m_pa_p`].
pub fn m_1d_info(bond: &mut BondData) -> (bool, MInfo) {
    let moving = bond.moving_alias.0 as u32;
    let fixed = bond.gm_alias_f().0 as u32;
    let value = |(ok, meas): (bool, f64)| {
        (
            ok,
            MInfo {
                meas: Some(meas),
                ..MInfo::default()
            },
        )
    };
    match moving.wrapping_add(fixed.wrapping_mul(8)) {
        0 => {
            let f = bond.gm_value_f();
            let g = bond.gm_value();
            value((true, (g - f).length()))
        }
        1 => value(m_l_p(bond)),
        3 => m_pa_p(bond),
        8 => value(m_p_l(bond)),
        9 => value(m_l_l_d(bond)),
        0x0B => m_pa_l(bond),
        0x18 => value(m_p_pa(bond)),
        0x19 => curve_measure("DCM2_m_l_pa", 0x78_a950),
        0x1B => curve_measure("DCM2_m_pa_pa", 0x78_b4a0),
        _ => (false, MInfo::default()),
    }
}

/// `DCM2_m_pa_p(bond, info)` (0x789f80): the geometry that moves is a curve with the alias 3, and the partner is a
/// point. O(k) in the iterations of `DCM2_dm_relax_parameter`.
///
/// 1. With the side 2 of the curve (`pn_discon_side`), t and the flag come from `DCM2_dm_relax_parameter(&t, order,
///    curve, data, partner, null)` (0x391ac0). Else t is `current_parameter` of the end of the curve, and the flag is
///    `false`.
/// 2. s = `2·(root ≠ 2) − 1` and s′ = −s, with the root 1 of the dimension data or the local root (+56). If
///    `anti_aligned_offset(curve, t)` (0x785540), s and s′ change places.
/// 3. P and P′ are slot 61 of the curve at t with `true` and the side, and n = `D3U_normalise(P′)`. The value is
///    `((f − P)·s) × n`, with f = `gm_value_f`. The info gets the value also for the flag `false`.
/// 4. With the flag, `DCM2_dm_set_help_parameter(curve, data, t, null)` (0x38c9b0) writes t to the end of the curve,
///    and the info gets the direction `(n.y, −n.x)·s′` and the parameter t.
///
/// # Panics
///
/// For a bond with no dimension data (the original reads it with no check), for a curve with no port of slot 61, and
/// for the panics of `DCM2_dm_relax_parameter` and `current_parameter`.
pub fn m_pa_p(bond: &mut BondData) -> (bool, MInfo) {
    use crate::construct::ellipse::{
        anti_aligned_offset, current_parameter_f, dm_relax_parameter, dm_set_help_parameter, pn_discon_side,
    };
    let Some(data) = bond.dimension else {
        panic!("DCM2_m_pa_p (0x789f80) of a bond with no dimension data comes with task B.3");
    };
    let globals = bond.globals;
    let view = globals.view;
    let curve = *bond.moving();
    let side = pn_discon_side(bond);
    let (ok, t) = if side == 2 {
        dm_relax_parameter(&data, bond.order, &curve, bond.fixed(), &globals)
    } else {
        (false, current_parameter_f(&data, bond.order, &view))
    };
    let root_two = bond.kept_root() == 2;
    let (mut s, mut s_dir) = (
        f64::from(2 * i32::from(!root_two) - 1),
        f64::from(2 * i32::from(root_two) - 1),
    );
    let (point, first) = crate::construct::spline_root::parametric_point(&curve, &view, t, side);
    let n = first.normalised();
    if anti_aligned_offset(&curve, &view, t, globals.linear) {
        std::mem::swap(&mut s, &mut s_dir);
    }
    let f = bond.gm_value_f();
    let mut info = MInfo {
        meas: Some(((f - point) * s).cross(n)),
        ..MInfo::default()
    };
    if ok {
        if let Some(d) = bond.dimension.as_mut() {
            dm_set_help_parameter(d, bond.order, curve.kind, t, view.state);
        }
        info.pos_dir = Some(Vec2::new(n.y, -n.x) * s_dir);
        info.t1 = Some(t);
    }
    (ok, info)
}

/// `DCM2_m_pa_l(bond, info)` (0x78b240): the geometry that moves is a curve with the alias 3, and the partner is a
/// line. O(k) in the iterations of `DCM2_dm_relax_parameter`.
///
/// 1. With the side 2 of the curve (`pn_discon_side`), t and the flag come from `DCM2_dm_relax_parameter`. Else t is
///    `current_parameter` of the end of the curve, and the flag is `true` (in `DCM2_m_pa_p` it is `false`).
/// 2. P is slot 61 of the curve at t with `true` and the side. s = `2·(root = 2) − 1`, with the root 1 of the
///    dimension data or the local root (+56).
/// 3. d = `gm_direction_f`, then f = `gm_value_f`. The value is `((P − f)·s) × d`, also for the flag `false`.
/// 4. With the flag, `DCM2_dm_set_help_parameter` writes t to the end of the curve, and the info gets the direction
///    `s·!n` with n = `D3U_normalise(gm_direction_f)` (a second read) and `!n` = (n.y, −n.x), and the parameter t.
///
/// # Panics
///
/// For a bond with no dimension data (the original reads it with no check), for a curve with no port of slot 61, and
/// for the panics of `DCM2_dm_relax_parameter` and `current_parameter`.
pub fn m_pa_l(bond: &mut BondData) -> (bool, MInfo) {
    use crate::construct::ellipse::{current_parameter_f, dm_relax_parameter, dm_set_help_parameter, pn_discon_side};
    let Some(data) = bond.dimension else {
        panic!("DCM2_m_pa_l (0x78b240) of a bond with no dimension data comes with task B.3");
    };
    let globals = bond.globals;
    let view = globals.view;
    let curve = *bond.moving();
    let side = pn_discon_side(bond);
    let (ok, t) = if side == 2 {
        dm_relax_parameter(&data, bond.order, &curve, bond.fixed(), &globals)
    } else {
        (true, current_parameter_f(&data, bond.order, &view))
    };
    let (point, _) = crate::construct::spline_root::parametric_point(&curve, &view, t, side);
    let s = f64::from(2 * i32::from(bond.kept_root() == 2) - 1);
    let d = bond.gm_direction_f();
    let f = bond.gm_value_f();
    let mut info = MInfo {
        meas: Some(((point - f) * s).cross(d)),
        ..MInfo::default()
    };
    if ok {
        if let Some(data) = bond.dimension.as_mut() {
            dm_set_help_parameter(data, bond.order, curve.kind, t, view.state);
        }
        let n = crate::measure::derivative::normalise(bond.gm_direction_f());
        info.pos_dir = Some(Vec2::new(n.y, -n.x) * s);
        info.t1 = Some(t);
    }
    (ok, info)
}

/// The sign of the measures of a line: `2·(root ≠ 2) − 1` with the root 1 of the dimension data, or the local root
/// (+56) of a bond with no dimension data ([`BondData::kept_root`]).
fn root_sign(bond: &BondData) -> f64 {
    f64::from(2 * i32::from(bond.kept_root() != 2) - 1)
}

/// `DCM2_m_l_p(bond, info)` (0xb23260): the geometry that moves is a line, and the partner is a point. The value is
/// `(s·(f − g)) × d`, with d = `gm_direction`, g = `gm_value`, and f = `gm_value_f`, read in this order. The flag
/// is `true`. O(1).
fn m_l_p(bond: &BondData) -> (bool, f64) {
    let sign = root_sign(bond);
    let direction = bond.gm_direction();
    let g = bond.gm_value();
    let f = bond.gm_value_f();
    (true, ((f - g) * sign).cross(direction))
}

/// `DCM2_m_p_l(bond, info)` (0xb22280): the geometry that moves is a point, and the partner is a line. The value is
/// `(s·(g − f)) × d`, with d = `gm_direction_f`, f = `gm_value_f`, and g = `gm_value`, read in this order. The flag
/// is `true`. O(1).
fn m_p_l(bond: &BondData) -> (bool, f64) {
    let sign = root_sign(bond);
    let direction = bond.gm_direction_f();
    let f = bond.gm_value_f();
    let g = bond.gm_value();
    (true, ((g - f) * sign).cross(direction))
}

/// `DCM2_m_p_pa(bond, info)` (0x789720): the geometry that moves is a point, and the partner is a curve with the
/// alias 3. O(k) in the iterations of `DCM2_dm_relax_parameter`.
///
/// 1. With the side 2 of the partner (`pn_discon_side_f`), t and the flag come from `DCM2_dm_relax_parameter(&t,
///    order ≠ 1, partner, data, point, null)` (0x391ac0). Else t is `current_parameter_f` of the end of the partner,
///    and the flag is `true`.
/// 2. s = `2·(root ≠ 2) − 1`, with the root 1 of the dimension data or the local root (+56).
/// 3. P and P′ are slot 61 of the partner at t with `true` and the side, and n = `D3U_normalise(P′)`. The value is
///    `((g − P)·s) × n`, with g = `gm_value`. The function writes the value also for the flag `false`. It has no
///    test of `anti_aligned_offset`, unlike [`m_pa_p`].
/// 4. With the flag, `DCM2_dm_set_help_parameter(partner, data, t, null)` (0x38c9b0) writes t to the end of the
///    partner if it has a help point, and the info gets the direction `(n.y, −n.x)·(−s)` and t. The port gives only
///    the value: the callers of [`m_1d`] read only `meas()`. The callers of this function have no help point at the
///    ends ([`takes_m_1d`]), thus the write of the help parameter has no effect.
///
/// # Panics
///
/// For a bond with no dimension data, for a partner that is not an ellipse or an offset of an ellipse (slot 61 of a
/// spline or of a conic, task B.3), for a help point at the end of the partner (the write of step 4, task G.7), and for the panics of
/// `DCM2_dm_relax_parameter` and `current_parameter_f`.
fn m_p_pa(bond: &BondData) -> (bool, f64) {
    use crate::construct::ellipse::{current_parameter_f, dm_relax_parameter, pn_discon_side_f};
    let Some(data) = bond.dimension else {
        panic!("DCM2_m_p_pa (0x789720) of a bond with no dimension data comes with task B.3");
    };
    let (partner, point) = (bond.fixed(), bond.moving());
    let view = bond.view();
    let side = pn_discon_side_f(bond);
    let (ok, t) = if side == 2 {
        dm_relax_parameter(&data, !bond.order, partner, point, &bond.globals)
    } else {
        (true, current_parameter_f(&data, !bond.order, view))
    };
    let sign = root_sign(bond);
    assert!(
        matches!(partner.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE),
        "slot 61 of the geometry type {} in DCM2_m_p_pa (0x789720) comes with task B.3",
        partner.kind.0
    );
    let (point, first) = crate::construct::spline_root::parametric_point(partner, view, t, side);
    let n = first.normalised();
    let g = bond.gm_value();
    let value = ((g - point) * sign).cross(n);
    assert!(
        !(ok && crate::construct::ellipse::help_point_available_at(&data, !bond.order, partner.kind)),
        "DCM2_dm_set_help_parameter (0x38c9b0) of DCM2_m_p_pa (0x789720) with a help point comes with task G.7"
    );
    (ok, value)
}

/// `DCM2_m_l_l_d(bond, info)` (0xb23a20): the distance of two lines. O(1).
///
/// a is the geometry that moves and b the partner. The order byte +40 at 0 exchanges them. The function reads the
/// directions (slot 52 with `(true, true)`) of a and b, then the base points (slot 51 with `true`) of a and b. If
/// `|da × db| > A` (`comisd` with `ja`: a NaN goes on), the lines are not parallel: the flag is `false`, and the
/// value is `|pa − pb|`. Else the flag is `true`, and the value is `(s·(pb − pa)) × da`.
fn m_l_l_d(bond: &BondData) -> (bool, f64) {
    let angular = bond.globals.angular;
    let (a, b) = if bond.order {
        (bond.moving(), bond.fixed())
    } else {
        (bond.fixed(), bond.moving())
    };
    let view = bond.view();
    let da = a.line_direction(view, true, true);
    let db = b.line_direction(view, true, true);
    let pa = a.line_base_point(view);
    let pb = b.line_base_point(view);
    if da.cross(db).abs() > angular {
        return (false, (pa - pb).length());
    }
    let sign = root_sign(bond);
    (true, ((pb - pa) * sign).cross(da))
}

#[cfg(test)]
mod tests;
