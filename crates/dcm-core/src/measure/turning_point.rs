//! The turning points of two geometries with help points (task S.3): `DCM2_gm_turning_point` (0x5cf0e0) and
//! `DCM2_gm_normal_tp` (0x5d0780), with their cases of a point, a line, and a circle.
//!
//! Each function reads the input help points `h1` and `h2` of the two geometries and writes the outputs `out1` and
//! `out2` with `new_vector` (help point slot 7). The original gives 1 for each pair that has a turning point, and 0
//! for a geometry type that has none. The `nr_info` argument is null in each caller of the port. The cases of a
//! circle and a point, a line, or a circle are `help_turning_point` of the module `help_root` (`circle_turning_point`,
//! 0x5ce3b0). The curves stop at the entry of their functions. The functions are internal to the crate.

use d3u::geom::Vec2;

use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::{ellipse_parameter, ellipse_point};
use crate::construct::ellipse_near::ellipse_ellipse_ntp;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::dimension_points::{HelpVector, line_near_point};
use crate::measure::help_root::help_turning_point;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::system::compute::ln_projected_point;

/// Stop at the entry of a function that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The inputs and the outputs of a turning point: the help points of the two geometries and the two outputs. The
/// original gives the six pointers in this sequence.
pub(crate) struct TurningPoints<'a> {
    /// The input help point of the first geometry
    pub h1: &'a HelpVector,
    /// The input help point of the second geometry
    pub h2: &'a HelpVector,
    /// The output help point of the first geometry
    pub out1: &'a mut HelpVector,
    /// The output help point of the second geometry
    pub out2: &'a mut HelpVector,
}

/// The globals that the turning points read: the view, L (manager globals +88), and option 17401
/// (`FCIRCLE_HELPPTS_55078`), which only two circles read.
#[derive(Clone, Copy)]
pub(crate) struct TurningGlobals<'a> {
    /// The present view
    pub view: &'a ViewContext,
    /// L, the linear resolution
    pub linear: f64,
    /// Option 17401
    pub flip: bool,
    /// The globals of the bonds, which the solve of two circles reads (the angular resolution and E)
    pub bond: Option<&'a BondGlobals>,
}

/// `DCM2_gm_turning_point(g1, h1, g2, h2, out1, out2, null)` (0x5cf0e0): the switch on the type of g1. O(1).
///
/// - A point: `point_turning_point` ([`point_turning_point`]).
/// - A line and a point: `out2` gets the point (slot 50), and `out1` gets the projection of `out2.vector(true)` onto
///   the line (`DCM2_ln_projected_point`).
/// - Two lines: `line_near_point(&q, g2, g1)` gives the point p on g1 and the base point q of g2. `out1` gets p and
///   `out2` gets q.
/// - A line and a different type: the function starts again with the two geometries (and the help points) in the
///   opposite order.
/// - A circle (the types 2 and 12): `circle_turning_point`. A point, a line, or a circle at g2 gives
///   [`help_turning_point`]. Other types call this function again with g2 first.
/// - Other types: 0.
///
/// # Panics
///
/// For the curves: `DCM2_ellipse_turning_point` (0x446fb0, the type 3), `DCM2_parametric_turning_point` (0x781de0,
/// the types 4 to 6, 18, 20, and 21), and `DCM2_offset_ellipse_turning_point` (0x5dab60, the type 19), task B.3. Also
/// for the panics of [`help_turning_point`].
pub(crate) fn gm_turning_point(
    g1: &BondGeometry,
    g2: &BondGeometry,
    hp: TurningPoints<'_>,
    globals: TurningGlobals<'_>,
) -> bool {
    let view = globals.view;
    match g1.kind.0 {
        0 => point_turning_point(g1, g2, hp, globals),
        1 => match g2.kind {
            GeometryKind::POINT => {
                hp.out2.new_vector(g2.value(view));
                let p = hp.out2.vector(view.state, true);
                hp.out1.new_vector(ln_projected_point(p, g1, view));
                true
            }
            GeometryKind::LINE => {
                let (p, q, _) = line_near_point(g2, g1, view, globals.linear);
                hp.out1.new_vector(p);
                hp.out2.new_vector(q);
                true
            }
            _ => gm_turning_point(g2, g1, hp.swapped(), globals),
        },
        2 | 12 => {
            if matches!(g2.kind.0, 0 | 1 | 2 | 12) {
                help_turning_point(
                    g1,
                    hp.h1,
                    g2,
                    hp.h2,
                    hp.out1,
                    hp.out2,
                    view,
                    globals.linear,
                    globals.flip,
                );
                true
            } else {
                gm_turning_point(g2, g1, hp.swapped(), globals)
            }
        }
        3 => not_ported("DCM2_ellipse_turning_point of DCM2_gm_turning_point", 0x44_6fb0, "B.3"),
        4..=6 | 18 | 20 | 21 => not_ported(
            "DCM2_parametric_turning_point of DCM2_gm_turning_point",
            0x78_1de0,
            "B.3",
        ),
        19 => not_ported(
            "DCM2_offset_ellipse_turning_point of DCM2_gm_turning_point",
            0x5d_ab60,
            "B.3",
        ),
        _ => false,
    }
}

impl<'a> TurningPoints<'a> {
    /// The same help points for the two geometries in the opposite order. O(1).
    fn swapped(self) -> Self {
        Self {
            h1: self.h2,
            h2: self.h1,
            out1: self.out2,
            out2: self.out1,
        }
    }
}

/// `point_turning_point(point, hp, g2, h2, out1, out2, nr)` (0x5cf2e0). O(1).
///
/// A g2 that is not a point gives `DCM2_gm_turning_point(g2, h2, point, hp, out2, out1, nr)`. For two points, `out1`
/// gets the first point and `out2` the second point (slot 50 with `true`). The result is 1.
fn point_turning_point(
    g1: &BondGeometry,
    g2: &BondGeometry,
    hp: TurningPoints<'_>,
    globals: TurningGlobals<'_>,
) -> bool {
    if g2.kind != GeometryKind::POINT {
        return gm_turning_point(g2, g1, hp.swapped(), globals);
    }
    hp.out1.new_vector(g1.value(globals.view));
    hp.out2.new_vector(g2.value(globals.view));
    true
}

/// `DCM2_gm_normal_tp(g1, h1, g2, h2, out1, out2, null)` (0x5d0780): the switch on the type of g1. O(1).
///
/// - A point: `point_turning_point` ([`point_turning_point`]), which calls [`gm_turning_point`] for a g2 that is not a
///   point.
/// - A line: the cases of a line of [`gm_turning_point`]. A g2 that is not a point or a line starts this function
///   again in the opposite order.
/// - A circle (the types 2 and 12): [`circle_normal_tp`].
/// - Other types: 0.
///
/// # Panics
///
/// For the curves: `DCM2_ellipse_normal_tp` (0x4485a0, the type 3) and `DCM2_parametric_normal_tp` (0x783620, the
/// types 4 to 6 and 18 to 21), task B.3. Also for the panics of [`circle_normal_tp`].
pub(crate) fn gm_normal_tp(
    g1: &BondGeometry,
    g2: &BondGeometry,
    hp: TurningPoints<'_>,
    globals: TurningGlobals<'_>,
) -> bool {
    match g1.kind.0 {
        0 => point_turning_point(g1, g2, hp, globals),
        1 if matches!(g2.kind.0, 0 | 1) => gm_turning_point(g1, g2, hp, globals),
        1 => gm_normal_tp(g2, g1, hp.swapped(), globals),
        2 | 12 => circle_normal_tp(g1, g2, hp, globals),
        3 => not_ported("DCM2_ellipse_normal_tp of DCM2_gm_normal_tp", 0x44_85a0, "B.3"),
        4..=6 | 18..=21 => not_ported("DCM2_parametric_normal_tp of DCM2_gm_normal_tp", 0x78_3620, "B.3"),
        _ => false,
    }
}

/// `circle_normal_tp(circle, hc, g2, h2, out1, out2)` (0x5cf9d0). O(1).
///
/// With c the centre (slot 53), h = `hc.vector(true)`, and r the radius (slot 54):
///
/// - A point g2: `out2` gets the point (slot 50). s = c + r·`D3U_normalise(out2.vector(true) − c)`. This is the case
///   of a point of `circle_turning_point`, thus [`help_turning_point`].
/// - A line g2 with the direction d (slot 52 with `true` and `true`): s = d·r + c.
/// - Then m = 2c − s, and `out1` gets m if |s − h| > |m − h| (`comisd` with `ja`: a NaN gives s), else s. For the
///   line, `out2` gets the projection of `out1.vector(true)` onto the line (`DCM2_ln_projected_point`).
/// - Two circles: [`circle_circle_normal_tp`].
/// - A type that is not a point, a line, or a circle: `DCM2_gm_normal_tp(g2, h2, circle, hc, out2, out1)`.
///
/// # Panics
///
/// For two circles with no bond globals in `globals`.
fn circle_normal_tp(
    circle: &BondGeometry,
    g2: &BondGeometry,
    hp: TurningPoints<'_>,
    globals: TurningGlobals<'_>,
) -> bool {
    let view = globals.view;
    match g2.kind.0 {
        0 => {
            help_turning_point(
                circle,
                hp.h1,
                g2,
                hp.h2,
                hp.out1,
                hp.out2,
                view,
                globals.linear,
                globals.flip,
            );
            true
        }
        1 => {
            let c = circle.value(view);
            let h = hp.h1.vector(view.state, true);
            let r = circle.radius(view);
            let d = g2.line_direction(view, true, true);
            let s = d * r + c;
            let m = c * 2.0 - s;
            hp.out1
                .new_vector(if (s - h).length() > (m - h).length() { m } else { s });
            let p = hp.out1.vector(view.state, true);
            hp.out2.new_vector(ln_projected_point(p, g2, view));
            true
        }
        2 | 12 => circle_circle_normal_tp(circle, g2, hp, globals),
        _ => gm_normal_tp(g2, circle, hp.swapped(), globals),
    }
}

/// The case of two circles of `circle_normal_tp` (0x5cf9d0, the decompiled lines 120 thru 167 and the case 3). O(k) in
/// the iterations of the solve, a maximum of 40.
///
/// The function reads the centre c1 of the first circle (slot 53, at the start of `circle_normal_tp`), then c1 again,
/// the centre c2, and the radii r1 and r2 (slot 54). E1 and E2 are the ellipses `DCM2_ellipse(null, c, (1, 0), r, r)`
/// of the two circles, with the help parameters `DCM2_help_point(E, false)`: t1 = `DCM2_ellipse_parameter(E1,
/// h1.vector(true) − c1)` and t2 the same for E2 (slot 8, `new_parameter`). The switch on the type of E1 (3) goes to
/// `DCM2_ellipse_normal_tp(E1, p1, E2, p2, p1, p2)` (0x4485a0), whose case 3 is [`ellipse_ellipse_ntp`] from
/// (`p1.parameter(true)`, `p2.parameter(true)`): p1 and p2 get the results o1 and o2. Then `out1` gets
/// `DCM2_ellipse_point(E1, p1.parameter(true))` and `out2` the point of E2 (slot 7). The result is the success of the
/// solve.
///
/// # Panics
///
/// With no bond globals in `globals`, and for the panics of the solve.
fn circle_circle_normal_tp(
    c1: &BondGeometry,
    c2: &BondGeometry,
    hp: TurningPoints<'_>,
    globals: TurningGlobals<'_>,
) -> bool {
    let view = globals.view;
    let bond = globals
        .bond
        .expect("the turning point of two circles reads the globals of the bonds");
    let _ = c1.value(view);
    let (p1, p2) = (c1.value(view), c2.value(view));
    let (r1, r2) = (c1.radius(view), c2.radius(view));
    let (e1, e2) = (circle_ellipse(p1, r1), circle_ellipse(p2, r2));
    let t1 = ellipse_parameter(&e1, hp.h1.vector(view.state, true) - p1, bond);
    let t2 = ellipse_parameter(&e2, hp.h2.vector(view.state, true) - p2, bond);
    circle_ellipses_normal_tp((&e1, &e2), (t1, t2), hp.out1, hp.out2, view, bond)
}

/// `DCM2_ellipse(null, c, (1, 0), r, r)` (0x43e5c0): the ellipse of a circle with the centre `c` and the radius `r`.
/// O(1).
fn circle_ellipse(centre: Vec2, r: f64) -> BondGeometry<'static> {
    BondGeometry::new(
        GeometryKind::ELLIPSE,
        GeometryValue::Ellipse {
            centre,
            direction: Vec2::new(1.0, 0.0),
            major_radius: r,
            minor_radius: r,
        },
    )
}

/// The common end of the two circles of `circle_normal_tp` (0x5cf9d0) and of `circle_normal_np` (0x5d0970): the help
/// parameters of the two ellipses get the parameters t1 and t2 (slot 8), the case 3 of `DCM2_ellipse_normal_tp`
/// (0x4485a0) solves [`ellipse_ellipse_ntp`] from them and writes the results o1 and o2, and `out1` and `out2` get the
/// points of the ellipses at the parameters (`DCM2_ellipse_point`, slot 7). The result is the success of the solve.
/// O(k) in the iterations of the solve.
fn circle_ellipses_normal_tp(
    (e1, e2): (&BondGeometry, &BondGeometry),
    (t1, t2): (f64, f64),
    out1: &mut HelpVector,
    out2: &mut HelpVector,
    view: &ViewContext,
    bond: &BondGlobals,
) -> bool {
    let (mut q1, mut q2) = (HelpParameter::new(false), HelpParameter::new(false));
    q1.new_parameter(t1, ParametricLimits::ELLIPSE, bond.epsilon);
    q2.new_parameter(t2, ParametricLimits::ELLIPSE, bond.epsilon);
    let (ok, o1, o2) = ellipse_ellipse_ntp(
        e1,
        e2,
        q1.parameter(view.state, true),
        q2.parameter(view.state, true),
        bond,
    );
    q1.new_parameter(o1, ParametricLimits::ELLIPSE, bond.epsilon);
    q2.new_parameter(o2, ParametricLimits::ELLIPSE, bond.epsilon);
    out1.new_vector(ellipse_point(e1, q1.parameter(view.state, true), view));
    out2.new_vector(ellipse_point(e2, q2.parameter(view.state, true), view));
    ok
}

/// The case of two circles of `circle_normal_np(c1, c2, h1, h2)` (0x5d0970), which `DCM2_gm_normal_np` (0x5d1650)
/// calls for a circle first. O(k) in the iterations of the solve.
///
/// The function reads the centre c1 (slot 53, at its start), then c1 again, the centre c2, the radii r1 and r2 (slot
/// 54), and r2 again. With u = `!D3U_normalise(c2 − c1)` = (y, −x) and p = c2 + r2·u, the ellipses of the circles get
/// the parameters t1 = `DCM2_ellipse_parameter(E1, p − c1)` and t2 = `DCM2_ellipse_parameter(E2, p − c2)`. Then the
/// steps of the two circles of `circle_normal_tp` ([`circle_ellipses_normal_tp`]) write `h1` and `h2`.
pub(crate) fn circle_circle_normal_np(
    c1: &BondGeometry,
    c2: &BondGeometry,
    h1: &mut HelpVector,
    h2: &mut HelpVector,
    bond: &BondGlobals,
) -> bool {
    let view = &bond.view;
    let _ = c1.value(view);
    let (p1, p2) = (c1.value(view), c2.value(view));
    let (r1, r2) = (c1.radius(view), c2.radius(view));
    let (e1, e2) = (circle_ellipse(p1, r1), circle_ellipse(p2, r2));
    let w = (p2 - p1).normalised();
    let p = p2 + Vec2::new(w.y, -w.x) * c2.radius(view);
    let t1 = ellipse_parameter(&e1, p - p1, bond);
    let t2 = ellipse_parameter(&e2, p - p2, bond);
    circle_ellipses_normal_tp((&e1, &e2), (t1, t2), h1, h2, view, bond)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, globals, line, point};
    use d3u::geom::Vec2;

    #[test]
    fn a_line_and_a_point_give_the_point_and_its_projection() {
        let view = globals().view;
        let (gl, gp) = (line((0.0, 1.0), (1.0, 0.0)), point(2.5, 3.0));
        let (h1, h2) = (HelpVector::default(), HelpVector::default());
        let (mut o1, mut o2) = (HelpVector::default(), HelpVector::default());
        let globals = TurningGlobals {
            view: &view,
            linear: 1.0e-8,
            flip: true,
            bond: None,
        };
        let hp = TurningPoints {
            h1: &h2,
            h2: &h1,
            out1: &mut o2,
            out2: &mut o1,
        };
        assert!(gm_turning_point(&gp, &gl, hp, globals));
        assert_eq!(o2.base, Vec2::new(2.5, 3.0), "the point");
        assert_eq!(o1.base, Vec2::new(2.5, 1.0), "the projection onto the line");
    }

    #[test]
    fn the_normal_point_of_a_circle_and_a_line_is_on_the_direction_of_the_line() {
        let view = globals().view;
        let (gc, gl) = (circle(0.0, 0.0, 2.0), line((0.0, 5.0), (1.0, 0.0)));
        let mut h1 = HelpVector::default();
        h1.new_vector(Vec2::new(-1.5, 0.1));
        let h2 = HelpVector::default();
        let (mut o1, mut o2) = (HelpVector::default(), HelpVector::default());
        let globals = TurningGlobals {
            view: &view,
            linear: 1.0e-8,
            flip: true,
            bond: None,
        };
        let hp = TurningPoints {
            h1: &h2,
            h2: &h1,
            out1: &mut o2,
            out2: &mut o1,
        };
        assert!(gm_normal_tp(&gl, &gc, hp, globals));
        assert_eq!(
            o1.base,
            Vec2::new(-2.0, 0.0),
            "the point of the circle nearer to the help point"
        );
        assert_eq!(o2.base, Vec2::new(-2.0, 5.0), "the projection onto the line");
    }
}
