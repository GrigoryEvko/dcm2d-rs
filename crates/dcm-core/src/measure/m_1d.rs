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
/// `DCM2_m_l_p`, 8 gives `DCM2_m_p_l`, and 9 gives `DCM2_m_l_l_d`. Each other case (an end with the alias 2 or a type
/// that is not an alias) gives the flag `false` and 0.0.
///
/// # Panics
///
/// For an end with the alias 3: `DCM2_m_pa_p` (0x789f80), `DCM2_m_pa_l` (0x78b240), `DCM2_m_p_pa` (0x789720),
/// `DCM2_m_l_pa` (0x78a950), and `DCM2_m_pa_pa` (0x78b4a0) come with task B.3.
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
        0x18 => curve_measure("DCM2_m_p_pa", 0x78_9720),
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
