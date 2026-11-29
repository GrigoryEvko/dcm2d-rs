//! The turning points of two geometries with help points (task S.3): `DCM2_gm_turning_point` (0x5cf0e0) and
//! `DCM2_gm_normal_tp` (0x5d0780), with their cases of a point, a line, and a circle.
//!
//! Each function reads the input help points `h1` and `h2` of the two geometries and writes the outputs `out1` and
//! `out2` with `new_vector` (help point slot 7). The original gives 1 for each pair that has a turning point, and 0
//! for a geometry type that has none. The `nr_info` argument is null in each caller of the port. The cases of a
//! circle and a point, a line, or a circle are `help_turning_point` of the module `help_root` (`circle_turning_point`,
//! 0x5ce3b0). The curves stop at the entry of their functions. The functions are internal to the crate.

use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::dimension_points::{HelpVector, line_near_point};
use crate::measure::help_root::help_turning_point;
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
/// - A type that is not a point, a line, or a circle: `DCM2_gm_normal_tp(g2, h2, circle, hc, out2, out1)`.
///
/// # Panics
///
/// For two circles: the ellipses of the two circles (`DCM2_ellipse::DCM2_ellipse` and `DCM2_ellipse_parameter`,
/// 0x5cfd87), task B.3.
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
        2 | 12 => not_ported("the two circles of circle_normal_tp", 0x5c_fd87, "B.3"),
        _ => gm_normal_tp(g2, circle, hp.swapped(), globals),
    }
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
