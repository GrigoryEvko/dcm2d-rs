//! The help point path of `DCM2_d_node::model_satisfied` (slot 259, 0x6fc570, the decompiled lines 168 to 289):
//! `relaxed_hps` (0x6fbcb0), `direction_at_hp` (0x6f6ef0), and `DCM2_d_node::half_spaces_satisfied` (0x412340).
//!
//! The four help points of the path are new help points of the two ends (`DCM2_help_point(g, 0)`): h1 and h2 get
//! the help points of the dimension data, and h3 and h4 get the turning points of the two geometries.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::DNode;
use super::{SS_HELP_POINTS_NOT_SATISFIED, SS_NOT_SATISFIED, SS_SATISFIED};
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::dim_end_help_point;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::dimension_points::{HelpVector, gm_projected_point};
use crate::measure::turning_point::{TurningGlobals, TurningPoints, gm_normal_tp, gm_turning_point};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::dimension::flags::NOT_NEGATIVE;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// Option 10270 (`FMS_CHECK_HP`, default 1): a help point that is farther than L from its turning point gives
/// `DCM_SS_HELP_POINTS_NOT_SATISFIED`.
const CHECK_HELP_POINTS: i32 = 10_270;

/// The bit 4 of d node +296: the sign of the value follows the root of chirality 1.
const ROOT_SIGN: u32 = 4;

/// Stop at the entry of a function that the port does not have.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) comes with task S.3")
}

/// A new help point of a geometry: `DCM2_help_point(g, false)` (0x61c740). O(1).
///
/// # Panics
///
/// For a geometry with no help vector: a curve gets a help parameter (task B.3), and other types get a null help
/// point in the original.
fn new_help_point(g: &BondGeometry) -> HelpVector {
    HelpVector::new(g.kind).unwrap_or_else(|| {
        not_ported(
            &format!(
                "the help point of the geometry type {} in DCM2_d_node::model_satisfied",
                g.kind.0
            ),
            0x6f_c570,
        )
    })
}

/// `relaxed_hps(data, g1, g2, h1, h2, h3, h4)` (0x6fbcb0): the help points of the two ends into h1 and h2, and their
/// turning points into h3 and h4. The result is the result of the turning point. O(1).
///
/// 1. `DCM2_dim_end::dm_help_point(g, hp)` (0x38c340) of end 0 (+32) on g1 writes h1, then of end 1 (+40) on g2
///    writes h2 ([`dim_end_help_point`]). Each result is `true` for an end with a help object.
/// 2. An end with no help object gets the projection (`DCM2_gm_projected_point`, with a null flag) of the help point of
///    the other end: h1 first, from `h2.vector(true)`, then h2, from `h1.vector(true)`.
/// 3. A NORMAL (the data type +8 is 18) uses `DCM2_gm_normal_tp(g1, h1, g2, h2, h3, h4, null)`, the other types
///    `DCM2_gm_turning_point` with the same arguments.
///
/// # Panics
///
/// For the panics of [`dim_end_help_point`], [`gm_projected_point`], and the turning points.
#[allow(clippy::too_many_arguments)]
fn relaxed_hps(
    data: &DimensionData,
    g1: &BondGeometry,
    g2: &BondGeometry,
    hp: [&mut HelpVector; 4],
    globals: &BondGlobals,
    linear: f64,
) -> bool {
    let [h1, h2, h3, h4] = hp;
    let view = &globals.view;
    *h1 = dim_end_help_point(data, true, g1, globals);
    let first = data.vectors[0].is_some();
    *h2 = dim_end_help_point(data, false, g2, globals);
    let second = data.vectors[1].is_some();
    if !first {
        h1.new_vector(gm_projected_point(h2.vector(view.state, true), g1, view).0);
    }
    if !second {
        h2.new_vector(gm_projected_point(h1.vector(view.state, true), g2, view).0);
    }
    let points = TurningPoints {
        h1,
        h2,
        out1: h3,
        out2: h4,
    };
    let turning = TurningGlobals {
        view,
        linear,
        flip: globals.circle_help_points,
    };
    if data.kind == ConstraintKind::NORMAL {
        gm_normal_tp(g1, g2, points, turning)
    } else {
        gm_turning_point(g1, g2, points, turning)
    }
}

/// `direction_at_hp(hp, g)` (0x6f6ef0): the direction of the geometry `g` at the help point `hp`. O(1).
///
/// - A circle (the types 2 and 12): `!normalised(c − hp.vector(true))` with c the centre (slot 53), that is (u.y,
///   −u.x) of the unit vector u (`D3U_vec2::normalised`, 0xb5f7f0, and `operator!`, 0xb5f1e0).
/// - A line: the direction (slot 52 with `true` and `true`).
///
/// # Panics
///
/// For the other types: the derivative of the curve at the parameter of the help point (slot 61), task B.3.
fn direction_at_hp(hp: &HelpVector, g: &BondGeometry, view: &ViewContext) -> Vec2 {
    match g.kind {
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            let u = (g.value(view) - hp.vector(view.state, true)).normalised();
            Vec2::new(u.y, -u.x)
        }
        GeometryKind::LINE => g.line_direction(view, true, true),
        _ => panic!(
            "the derivative of the geometry type {} in direction_at_hp (0x6f6ef0) comes with task B.3",
            g.kind.0
        ),
    }
}

impl<F: Application> System<F> {
    /// The help point path of `DCM2_d_node::model_satisfied` (0x6fc570) for the d node `d`, with L the linear
    /// resolution of the check (manager globals +88): a `DCM_satisfied_status`. O(1).
    ///
    /// 1. [`relaxed_hps`] gives the help points h1 and h2 and the turning points h3 and h4. A result 0 gives 1.
    /// 2. e1 = |h1 − h3| and e2 = |h2 − h4|. If g1 has a p node for `d` (`DCM2_g_node::parameter_node`) and e1 > L,
    ///    the result is 1. The same for g2 and e2.
    /// 3. If ||h3 − h4| − |v|| > L, with v slot 95 ([`Self::solved_value`]), the result is 1.
    /// 4. A TANGENT with a tangent alignment a that is not 2 or 3 (an unsigned compare of a − 2 with 1): with s = 1
    ///    for a = 0, else −1, and the directions t3 and t4 of [`direction_at_hp`] at h3 on g1 and at h4 on g2, the
    ///    result is 1 if s·(t3 · t4) ≤ 0.
    /// 5. Slot 208 (`normal_d_node`, 0x287630) of the base class gives null.
    /// 6. [`Self::half_spaces_satisfied`] of h3 and h4 `false` gives 1. Else the result is 3 if e1 ≤ L and e2 ≤ L, or
    ///    if option 10270 (`FMS_CHECK_HP`) is off, else 4 (`DCM_SS_HELP_POINTS_NOT_SATISFIED`).
    ///
    /// Each compare is `comisd`: a NaN gives `false` for `>` and `≤`.
    ///
    /// Measured with `gdb` at 0x6fca91 in the CAD model of the seed 179 (the DISTANCE 5 of the point 4 and the circle 2
    /// with a help point on the circle): h1 and h3 are `0xBFE873921B765B68 0x4002136CDA15AD2A`, and h2 and h4 are
    /// `0x400790F89D96525C 0x3FFB666F6746DF50`. The port gives the same bits.
    ///
    /// # Panics
    ///
    /// For a NORMAL d node (`DCM2_normal_d_node::normal_d_node`, 0x743eb0, task S.3), for a part child at an end
    /// (task K.3), and for the panics of [`relaxed_hps`], [`direction_at_hp`], and [`Self::half_spaces_satisfied`].
    pub(super) fn help_points_model_satisfied(&self, d: Id<DNode>) -> i32 {
        let node = &self.d_nodes[d];
        assert!(
            node.kind != ConstraintKind::NORMAL,
            "DCM2_normal_d_node::normal_d_node (0x743eb0) in DCM2_d_node::model_satisfied (0x6fc570) comes with task S.3"
        );
        self.assert_no_satisfied_reads(d);
        let globals = self.bond_globals();
        let view = globals.view;
        let linear = self.globals.resolutions.linear;
        let [n1, n2] = node.bonds.map(|h| self.bonds[h].g_node);
        let quiet = |g| BondGeometry {
            frustum: None,
            ..self.bond_geometry(g)
        };
        let (g1, g2) = (quiet(n1), quiet(n2));
        let (mut h1, mut h2) = (new_help_point(&g1), new_help_point(&g2));
        let (mut h3, mut h4) = (new_help_point(&g1), new_help_point(&g2));
        let hp = [&mut h1, &mut h2, &mut h3, &mut h4];
        if !relaxed_hps(&node.data, &g1, &g2, hp, &globals, linear) {
            return SS_NOT_SATISFIED;
        }
        let [p1, p2, p3, p4] = [&h1, &h2, &h3, &h4].map(|h| h.vector(view.state, true));
        let e1 = (p1 - p3).length();
        let e2 = (p2 - p4).length();
        if self.existing_p_node(n1, d).is_some() && e1 > linear {
            return SS_NOT_SATISFIED;
        }
        if self.existing_p_node(n2, d).is_some() && e2 > linear {
            return SS_NOT_SATISFIED;
        }
        if ((p3 - p4).length() - self.solved_value(d).abs()).abs() > linear {
            return SS_NOT_SATISFIED;
        }
        if node.kind == ConstraintKind::TANGENT {
            let a = node.data.tan_alignment();
            if (a.wrapping_sub(2) as u32) > 1 {
                let s = if a == 0 { 1.0 } else { -1.0 };
                let (t3, t4) = (direction_at_hp(&h3, &g1, &view), direction_at_hp(&h4, &g2, &view));
                if s * t3.dot(t4) <= 0.0 {
                    return SS_NOT_SATISFIED;
                }
            }
        }
        if !self.half_spaces_satisfied(d, &h3, &h4) {
            return SS_NOT_SATISFIED;
        }
        if (e1 <= linear && e2 <= linear) || !self.globals.options.flag(CHECK_HELP_POINTS) {
            SS_SATISFIED
        } else {
            SS_HELP_POINTS_NOT_SATISFIED
        }
    }

    /// `DCM2_d_node::half_spaces_satisfied(h1, h2, null, null)` (0x412340) of the base class. O(1).
    ///
    /// A type that is not DISTANCE gives `true`. A DISTANCE with an equal distance handler (+288) asks slot 4 of the
    /// handler. Else the result is [`Self::specified_half_spaces_satisfied`].
    ///
    /// # Panics
    ///
    /// For a handler (`DCM2_equal_distance_handler::half_spaces_satisfied`, 0x46f230, task S.3), and for the panics of
    /// [`Self::specified_half_spaces_satisfied`].
    fn half_spaces_satisfied(&self, d: Id<DNode>, h1: &HelpVector, h2: &HelpVector) -> bool {
        if self.d_nodes[d].kind != ConstraintKind::DISTANCE {
            return true;
        }
        if self.an_internal_equal_distance(d) {
            not_ported(
                "DCM2_equal_distance_handler::half_spaces_satisfied of DCM2_d_node::half_spaces_satisfied",
                0x46_f230,
            );
        }
        self.specified_half_spaces_satisfied(d, h1, h2)
    }

    /// `DCM2_d_node::specified_half_spaces_satisfied(h1, h2)` (0x40efa0). O(1).
    ///
    /// 1. v is slot 95 ([`Self::solved_value`]). With the bit 4 of +296, v changes its sign if the root of chirality 1
    ///    is not 1.
    /// 2. The flag n is `true`, unless the bit `NOT_NEGATIVE` of the data (+123 bit 0x20) is set and the d node has no
    ///    variable (+128) or −L ≤ v. Then n is `v < 0` for a DISTANCE (with the bit), else `false`.
    /// 3. The half space of end 0 (+92) and then of end 1 (+96): 0 (`DCM_HALF_SPACE_NOT_SPECIFIED`) gives `true`. Else
    ///    `DCM2_d_node_util::half_space_satisfied` (0x417af0) decides.
    ///
    /// # Panics
    ///
    /// For a specified half space: `DCM2_d_node_util::half_space_satisfied` (0x417af0), task S.3.
    fn specified_half_spaces_satisfied(&self, d: Id<DNode>, _h1: &HelpVector, _h2: &HelpVector) -> bool {
        let node = &self.d_nodes[d];
        let mut v = self.solved_value(d);
        if node.flags & ROOT_SIGN != 0 && node.data.root(1) != 1 {
            v = -v;
        }
        let not_negative = node.data.flags & NOT_NEGATIVE != 0;
        let linear = self.globals.resolutions.linear;
        let _negative = if not_negative && (!self.dimension_has_variable(d) || -linear <= v) {
            node.kind == ConstraintKind::DISTANCE && v < 0.0
        } else {
            true
        };
        if node.data.half_spaces.iter().any(|&h| h != 0) {
            not_ported(
                "DCM2_d_node_util::half_space_satisfied of specified_half_spaces_satisfied",
                0x41_7af0,
            );
        }
        true
    }
}
