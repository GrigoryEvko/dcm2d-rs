//! `DCM2_m_1d` (0xb23d60): the one-dimensional measure of a bond, and its callees for points and lines.
//!
//! `DCM2_dm_distance` (0x395570) uses this measure for the root 0 with no help point, and for two lines. The
//! measure reads the aliases of the two geometries (slot 3): a point and a circle have the alias 0, a line has the
//! alias 1, and the curves have the alias 3. Thus a point and a circle give the distance of the centres.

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

/// `DCM2_m_1d(bond, info)` (0xb23d60). The result is the flag of the function and `DCM2_m_info::meas()` (0xb23f50):
/// the value if the function writes it, else 0.0. O(1).
///
/// The case is `+144 + 8·gm_alias_f` as an unsigned value: 0 gives `|gm_value − gm_value_f|`, 1 gives
/// `DCM2_m_l_p`, 8 gives `DCM2_m_p_l`, 9 gives `DCM2_m_l_l_d`, and 0x18 gives `DCM2_m_p_pa`. Each other case (an end
/// with the alias 2 or a type that is not an alias) gives the flag `false` and 0.0.
///
/// # Panics
///
/// For the other cases with the alias 3: `DCM2_m_pa_p` (0x789f80), `DCM2_m_pa_l` (0x78b240), `DCM2_m_l_pa`
/// (0x78a950), and `DCM2_m_pa_pa` (0x78b4a0) come with task B.3. Also for the panics of `DCM2_m_p_pa`.
#[must_use]
pub fn m_1d(bond: &BondData) -> (bool, f64) {
    let moving = bond.moving_alias.0 as u32;
    let fixed = bond.gm_alias_f().0 as u32;
    match moving.wrapping_add(fixed.wrapping_mul(8)) {
        0 => {
            let f = bond.gm_value_f();
            let g = bond.gm_value();
            (true, (g - f).length())
        }
        1 => m_l_p(bond),
        3 => curve_measure("DCM2_m_pa_p", 0x78_9f80),
        8 => m_p_l(bond),
        9 => m_l_l_d(bond),
        0x0B => curve_measure("DCM2_m_pa_l", 0x78_b240),
        0x18 => m_p_pa(bond),
        0x19 => curve_measure("DCM2_m_l_pa", 0x78_a950),
        0x1B => curve_measure("DCM2_m_pa_pa", 0x78_b4a0),
        _ => (false, 0.0),
    }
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
///    `((g − P)·s) × n`, with g = `gm_value`. The function writes the value also for the flag `false`.
/// 4. With the flag, `DCM2_dm_set_help_parameter(partner, data, t, null)` (0x38c9b0) writes t to the end of the
///    partner if it has a help point, and the info gets the direction `(n.y, −n.x)·(−s)` and t. The port gives only
///    the value: the callers of [`m_1d`] read only `meas()`. The callers of this function have no help point at the
///    ends ([`takes_m_1d`]), thus the write of the help parameter has no effect.
///
/// # Panics
///
/// For a bond with no dimension data, for a partner that is not an ellipse (slot 61 of a spline or of an offset
/// curve, task B.3), for a help point at the end of the partner (the write of step 4, task G.7), and for the panics of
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
        partner.kind == GeometryKind::ELLIPSE,
        "slot 61 of the geometry type {} in DCM2_m_p_pa (0x789720) comes with task B.3",
        partner.kind.0
    );
    let eval = partner.ellipse_evaluator(view, t, true);
    let n = eval.first.normalised();
    let g = bond.gm_value();
    let value = ((g - eval.point) * sign).cross(n);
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
