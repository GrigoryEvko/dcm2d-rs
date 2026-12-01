//! `DCM2_equal_derivative_d_node` (0x148 bytes, vtable 0xdbf128, constructor 0x45edb0): the d node of the types 19
//! (`EQUAL_DIRECTION`), 20 (`EQUAL_CURVATURE`), 21 (`EQUAL_FIRST_DERIVATIVE`), 22 (`EQUAL_SECOND_DERIVATIVE`), and 36
//! (`EQUAL_CURVATURE_DERIVATIVE`) of `add_d` with no t nodes.
//!
//! The partition `add_d` (0x6506a0) makes this class for these types if `use_t_nodes` (0xaf7ca0) is false. Else it
//! calls `DCM2_make_t_equal_derivative_d_node` (0xaf5140), which the port does not have. The class has two fields more
//! than a plain d node: the three bytes +312 thru +314 (`is_curvature` of each status slot, the constructor writes 1
//! into each), and the equal size at +320 (null after the constructor, `construct` writes it).
//!
//! The slots that the class replaces in the vtable of `DCM2_d_node` (0xdb7590), read from the relocations of the
//! vtable (0xdbf138 is slot 0): 21 (`erase`, 0x45f5f0, a thunk to the base function), 37 (`clean_up`, 0x45f5e0), 42
//! (`compute_output_status`, 0x45f600), 77 (`equal_size`, 0x461490), 192 (`get_help_parameters`, 0x45e210), 193
//! (`help_points`, 0x45dcd0), 194 (`update_help_points`, 0x45fcd0), 205 (`is_curvature`, 0x45db60), 242 and 243
//! (`equal_derivative_d_node`, 0x461470 and 0x461480, the node itself), 258 (`set_alignment`, 0x45f240), and 259
//! (`model_satisfied`, 0x6fb690). The slots 150 and 151 are the export functions.

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::System;
use super::nodes::{DNode, GNode};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::GeometryKind;

/// The ed alignment `DCM_ED_ALIGNMENT_CURRENT` (2): `set_alignment` measures the present alignment.
const ED_ALIGNMENT_CURRENT: i32 = 2;
/// The side `DCM_PN_DEFAULT` (2) of `DCM2_dim_end::pn_discon_side` (0x389400) for an end with bit 4 of +36 clear.
const PN_DEFAULT: i32 = 2;

/// The fields of a `DCM2_equal_derivative_d_node` after the fields of the base class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EqualDerivativeClass {
    /// The bytes +312 thru +314: `is_curvature` (slot 205, 0x45db60) of each status slot (`DCM2_at_to_sid` of the
    /// apply state). The constructor writes 1 into each, and `set_is_curvature` (0x45f2a0) writes one of them.
    pub is_curvature: [bool; 3],
    /// The equal size g node at +320 (slot 77, 0x461490), or `None` (a null pointer). The constructor and slot 37
    /// (`clean_up`, 0x45f5e0) write null.
    pub equal_size: Option<Id<GNode>>,
}

impl Default for EqualDerivativeClass {
    fn default() -> Self {
        Self {
            is_curvature: [true; 3],
            equal_size: None,
        }
    }
}

/// The slots of `DCM2_equal_derivative_d_node` (vtable 0xdbf128) that have no port: (slot, name, address). The
/// destructors, the export functions, and the slots with a port are not in the table. A ported function of the base
/// class stops at these slots.
pub const EQUAL_DERIVATIVE_D_OVERRIDES: [(u16, &str, u32); 7] = [
    (192, "DCM2_equal_derivative_d_node::get_help_parameters", 0x45_e210),
    (193, "DCM2_equal_derivative_d_node::help_points", 0x45_dcd0),
    (194, "DCM2_equal_derivative_d_node::update_help_points", 0x45_fcd0),
    (205, "DCM2_equal_derivative_d_node::is_curvature", 0x45_db60),
    (242, "DCM2_equal_derivative_d_node::equal_derivative_d_node", 0x46_1470),
    (243, "DCM2_equal_derivative_d_node::equal_derivative_d_node", 0x46_1480),
    (259, "DCM2_equal_derivative_d_node::model_satisfied", 0x6f_b690),
];

/// Return `true` for the types of the class: 19 thru 22 and 36.
#[must_use]
pub const fn is_equal_derivative_type(kind: i32) -> bool {
    matches!(kind, 19..=22 | 36)
}

/// The first and the second derivatives (P′(t), P″(t)) of slot 61 (`parametric_evaluator(t, null, &P′, &P″, null,
/// true, side, false)`) of an ellipse, a copy of an ellipse, or a spline. `lg` is Lg (g2 globals +88). O(p²) in the
/// degree of a spline.
///
/// # Panics
///
/// For the other types (task B.3), and for the panics of the evaluators.
fn derivatives(b: &BondGeometry<'_>, ctx: &ViewContext, t: f64, side: i32, lg: f64) -> (Vec2, Vec2) {
    match b.kind {
        GeometryKind::ELLIPSE if b.copy => {
            let e = b.copy_ellipse_evaluator(ctx, t, true, lg);
            (e.first, e.second)
        }
        GeometryKind::ELLIPSE => {
            let e = b.ellipse_evaluator(ctx, t, true);
            (e.first, e.second)
        }
        GeometryKind::SPLINE => {
            let e = b.spline_evaluator(ctx, t, true, side);
            (e.first, e.second)
        }
        kind => panic!(
            "slot 61 (parametric_evaluator) of the geometry type {} in current_alignment (0x45ee00) comes with task B.3",
            kind.0
        ),
    }
}

/// `DCM2_geometry::curvature(t, true, side)` (0x773870) of an ellipse or of a geometry whose `alias()` is 3. O(p²) in
/// the degree of a spline.
///
/// - An ellipse (the type 3): t′ = `map_to_period(t, E, 2π, 0)`, (s, c) = `sincos(t′)`, a and b the radii (slots 57 and
///   58 with `true`), and w = (c·c)·(b·b) + (a·a)·(s·s). If w ≤ Lg·Lg, the result is 1/Lg. Else a·b / (w·√w).
/// - A parametric geometry: P′ and P″ of slot 61. With l = |P′|² and x = P′ × P″: if l ≤ Lg·Lg, the result is 0 if
///   |x| < Lg·Lg (`cmpltsd`), else 1/Lg. Else x / (l·√l).
///
/// # Panics
///
/// For an ellipse with a radius less than Lg (`parametric_accuracy`, slot 187, task B.3), for other geometries (task
/// B.3), and for the panics of [`derivatives`].
fn curvature(b: &BondGeometry<'_>, t: f64, side: i32, globals: &crate::construct::bond::BondGlobals) -> f64 {
    let (ctx, lg) = (&globals.view, globals.accuracy);
    let inverse = 1.0 / lg;
    if b.kind == GeometryKind::ELLIPSE && !b.copy {
        let t = crate::model::help_parameter::map_to_period(t, globals.epsilon, core::f64::consts::TAU, 0.0);
        let (s, c) = d3u::maths::sincos(t);
        let a = b.ellipse_major_radius(ctx, true);
        let r = b.ellipse_minor_radius(ctx, true);
        let w = (c * c) * (r * r) + (a * a) * (s * s);
        if w <= lg * lg {
            return inverse;
        }
        assert!(
            !(lg > a || lg > r),
            "DCM2_geometry::curvature (0x773870) of an ellipse with a radius less than Lg comes with task B.3"
        );
        return (a * r) / (w * d3u::maths::sqrt(w));
    }
    let (d1, d2) = derivatives(b, ctx, t, side, lg);
    let l = d1.length_squared();
    if l <= lg * lg {
        return if d1.cross(d2).abs() < lg * lg { 0.0 } else { inverse };
    }
    d1.cross(d2) / (l * d3u::maths::sqrt(l))
}

/// `DCM2_geometry::radius_of_curvature(t, true, side)` (0x773bc0) of an ellipse or of a geometry whose `alias()` is 3.
/// O(p²) in the degree of a spline.
///
/// - An ellipse (the type 3): t′, (s, c), a, and b as in [`curvature`]. If a·b > Lg·Lg, the result is w·√w / (a·b)
///   with w = (b·b)·(c·c) + (a·a)·(s·s).
/// - A parametric geometry: P′ and P″ of slot 61, l = |P′|², and x = P′ × P″. If |x| > Lg·Lg, the result is l·√l / x.
///   Else, if l < Lg·Lg, the result is −Lg for x < 0 (`cmpltsd`) and Lg else.
///
/// # Panics
///
/// For an ellipse with a·b ≤ Lg·Lg, for a parametric geometry with |x| ≤ Lg·Lg ≤ l (the test of the tangents at the
/// limits, slot 66), and for other geometries (task B.3). Also for the panics of [`derivatives`].
fn radius_of_curvature(b: &BondGeometry<'_>, t: f64, side: i32, globals: &crate::construct::bond::BondGlobals) -> f64 {
    let (ctx, lg) = (&globals.view, globals.accuracy);
    if b.kind == GeometryKind::ELLIPSE && !b.copy {
        let t = crate::model::help_parameter::map_to_period(t, globals.epsilon, core::f64::consts::TAU, 0.0);
        let a = b.ellipse_major_radius(ctx, true);
        let r = b.ellipse_minor_radius(ctx, true);
        let ab = a * r;
        assert!(
            ab > lg * lg || ab.is_nan(),
            "DCM2_geometry::radius_of_curvature (0x773bc0) of an ellipse with a·b ≤ Lg·Lg comes with task B.3"
        );
        let (s, c) = d3u::maths::sincos(t);
        let w = (r * r) * (c * c) + (a * a) * (s * s);
        return (w * d3u::maths::sqrt(w)) / ab;
    }
    let (d1, d2) = derivatives(b, ctx, t, side, lg);
    let x = d1.cross(d2);
    let l = d1.length_squared();
    if x.abs() > lg * lg {
        return (l * d3u::maths::sqrt(l)) / x;
    }
    assert!(
        lg * lg > l || l.is_nan(),
        "DCM2_geometry::radius_of_curvature (0x773bc0) with a small curvature on a regular point comes with task B.3"
    );
    if x < 0.0 { -lg } else { lg }
}

impl<F: Application> System<F> {
    /// Return the fields of the equal derivative class of `d`, or `None` for a d node of a different class. O(1).
    #[must_use]
    pub fn equal_derivative_class(&self, d: Id<DNode>) -> Option<&EqualDerivativeClass> {
        self.d_nodes[d].equal_derivative.as_ref()
    }

    /// The stop of `stop_at_override` for a `DCM2_equal_derivative_d_node`. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If the class replaces `slot` with a function that has no port ([`EQUAL_DERIVATIVE_D_OVERRIDES`]): tasks B.3
    /// and B.4.
    pub(crate) fn stop_at_equal_derivative_override(&self, d: Id<DNode>, slot: u16) {
        if self.equal_derivative_class(d).is_none() {
            return;
        }
        if let Some(&(_, name, address)) = EQUAL_DERIVATIVE_D_OVERRIDES.iter().find(|o| o.0 == slot) {
            panic!("{name} ({address:#x}, slot {slot} of an equal derivative d node) comes with tasks B.3 and B.4");
        }
    }

    /// `DCM2_equal_derivative_d_node::set_alignment(null)` (slot 258, 0x45f240). O(1) for a line and an ellipse.
    ///
    /// The cached ed alignment (`DCM2_dimension_data::ed_alignment`, 0x385dd0: +76, because the manager globals byte
    /// +146 is 0) gives a. The value `DCM_ED_ALIGNMENT_CURRENT` (2) takes the present alignment
    /// ([`Self::current_ed_alignment`]) in its place. Then the measured side (bit 0x10 of the flag word +120) is set if
    /// the result is 0, and clear for each other result. No counter changes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::current_ed_alignment`].
    pub(crate) fn equal_derivative_set_alignment(&mut self, d: Id<DNode>) {
        let a = self.d_nodes[d].data.alignments[1];
        let result = if a == ED_ALIGNMENT_CURRENT {
            i32::from(self.current_ed_alignment(d))
        } else {
            a
        };
        let data = &mut self.d_nodes[d].data;
        if result == 0 {
            data.flags |= flags::MEASURED_SIDE;
        } else {
            data.flags &= !flags::MEASURED_SIDE;
        }
    }

    /// The parameter and the side of the end `i` of `d` for the curve evaluations of the class: `parameter_value`
    /// (0x389830, `parameter(true)` of the help object in the apply state) if the end has a help object, else 0.0, and
    /// `pn_discon_side` (0x389400) of the end. O(1).
    ///
    /// `pn_discon_side` gives 2 (`DCM_PN_DEFAULT`) if bit 4 of the mask +36 is clear, else 1 if bit 5 is clear and 0 if
    /// it is set.
    ///
    /// # Panics
    ///
    /// For a help vector at the end: slot 4 of a help vector (task G.7).
    pub(crate) fn equal_derivative_end_parameter(&self, d: Id<DNode>, i: usize) -> (f64, i32) {
        let data = &self.d_nodes[d].data;
        assert!(
            data.vectors[i].is_none(),
            "DCM2_dim_end::parameter_value (0x389830) of a help vector comes with task G.7"
        );
        let Some(end) = data.parameters[i] else {
            return (0.0, PN_DEFAULT);
        };
        let t = end.help.parameter(self.globals.apply_state, true);
        let side = if end.mask & 0x10 == 0 {
            PN_DEFAULT
        } else {
            i32::from(end.mask & 0x20 == 0)
        };
        (t, side)
    }

    /// `DCM2_equal_derivative_d_node::current_alignment()` (0x45ee00): `true` if the derivatives of the two ends point
    /// to opposite sides. O(p²) in the degree of a spline.
    ///
    /// The geometries are g1 (the bond +120) and g2 (its pair), and the parameters and the sides come from
    /// [`Self::equal_derivative_end_parameter`]. Each sign test is `comisd` with `setb` against 0, thus a NaN gives
    /// `true`. The cases of the type:
    ///
    /// - `EQUAL_DIRECTION` (19): the vector of an end is P′ of slot 61 at its parameter for a geometry whose `alias()`
    ///   (slot 3) is 3, the direction of slot 172 (`direction(true, true)`) for a line (the type +24 is 1), and (0, 0)
    ///   for other geometries. The result is `D3U_vec2::operator%(v1, v2) < 0` (the scalar product).
    /// - `EQUAL_CURVATURE` (20): R₁ = [`radius_of_curvature`] of g1. If 0.01·L/A > |R₁| (`comisd` with `jbe`), the
    ///   result is R₁·R₂ < 0 with R₂ of g2. Else κ₁·κ₂ < 0 with [`curvature`], g1 first.
    /// - `EQUAL_FIRST_DERIVATIVE` (21) and `EQUAL_SECOND_DERIVATIVE` (22): P′ (or P″) of slot 61 of each end, and
    ///   the result is the scalar product < 0.
    ///
    /// # Panics
    ///
    /// For the type 36 (`curvature_derivative`, 0x7757e0, task B.3), and for the panics of [`derivatives`],
    /// [`curvature`], and [`radius_of_curvature`].
    pub(crate) fn current_ed_alignment(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let globals = self.bond_globals();
        let view = globals.view;
        let (t1, side1) = self.equal_derivative_end_parameter(d, 0);
        let (t2, side2) = self.equal_derivative_end_parameter(d, 1);
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let negative = |x: f64| crate::branch::jb(x, 0.0);
        match kind {
            19 => {
                let vector = |g: Id<GNode>, b: &BondGeometry<'_>, t: f64, side: i32| -> Vec2 {
                    if self.alias_is_parametric(g) {
                        derivatives(b, &view, t, side, globals.accuracy).0
                    } else if b.kind == GeometryKind::LINE {
                        b.direction(&view)
                    } else {
                        Vec2::ZERO
                    }
                };
                let v1 = vector(g1, &b1, t1, side1);
                let v2 = vector(g2, &b2, t2, side2);
                negative(v1.dot(v2))
            }
            20 => {
                let r1 = radius_of_curvature(&b1, t1, side1, &globals);
                let limit = (0.01 * self.globals.resolutions.linear) / self.globals.resolutions.angular;
                if crate::branch::jbe(limit, r1.abs()) {
                    let k1 = curvature(&b1, t1, side1, &globals);
                    negative(curvature(&b2, t2, side2, &globals) * k1)
                } else {
                    negative(r1 * radius_of_curvature(&b2, t2, side2, &globals))
                }
            }
            21 | 22 => {
                let pick = |(first, second): (Vec2, Vec2)| if kind == 21 { first } else { second };
                let v1 = pick(derivatives(&b1, &view, t1, side1, globals.accuracy));
                let v2 = pick(derivatives(&b2, &view, t2, side2, globals.accuracy));
                negative(v1.dot(v2))
            }
            _ => panic!(
                "DCM2_equal_derivative_d_node::current_alignment (0x45ee00) of the type {kind} comes with task B.3"
            ),
        }
    }

    /// `alias()` (slot 3 of the geometry, 0x5b03c0) is 3: the types 3 thru 6 and 18 thru 21. The types 2 and 12 give
    /// 0, and the other types give the type. O(1).
    #[must_use]
    pub fn alias_is_parametric(&self, g: Id<GNode>) -> bool {
        matches!(self.geometry(g).kind.0, 3..=6 | 18..=21)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1, the ellipse 2 (the centre (0, 0), the major direction (1, 0), the radii 2 and 1), the
    /// help parameter `t` of the EQUAL_DIRECTION 9 on the ellipse, and the EQUAL_DIRECTION 9 of the line and the
    /// ellipse.
    fn line_and_ellipse(direction: [f64; 2], t: f64, alignment: Option<i32>) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 3.0], direction)),
            (2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0)),
        ]);
        app.dimensions.insert(9, (DType::EqualDirection, 0.0));
        app.help_parameters.borrow_mut().insert((9, 2), t);
        app.ed_alignment_answer = alignment;
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        s.app.take_log();
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("an EQUAL_DIRECTION");
        (s, d)
    }

    #[test]
    fn an_equal_direction_of_a_line_and_an_ellipse_asks_its_parameter_and_its_alignment() {
        let (s, d) = line_and_ellipse([1.0, 0.0], core::f64::consts::FRAC_PI_2, None);
        // Measured in the recorded wide session of the seed 1804: the type, the parameter of the ellipse two times
        // (no callback in the encode), then the ed alignment.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "ellipse_dimension_parameter(9, 2)",
                "ellipse_dimension_parameter(9, 2)",
                "equal_derivative_alignment(9)"
            ]
        );
        assert_eq!(s.equal_derivative_class(d), Some(&EqualDerivativeClass::default()));
        let node = &s.d_nodes[d];
        assert_eq!(node.data.help_points, [false, true]);
        assert_eq!(node.data.alignments[1], ED_ALIGNMENT_CURRENT);
        assert_eq!(s.partitions[s.main].global_data.equal_derivatives, 1);
    }

    #[test]
    fn the_current_alignment_compares_the_line_and_the_tangent_of_the_ellipse() {
        // At t = π/2, P′ = (−2, 0): a line along (1, 0) is anti-aligned, thus the measured side is clear.
        let (s, d) = line_and_ellipse([1.0, 0.0], core::f64::consts::FRAC_PI_2, None);
        assert!(s.current_ed_alignment(d));
        assert_eq!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
        let (s, d) = line_and_ellipse([-1.0, 0.0], core::f64::consts::FRAC_PI_2, None);
        assert!(!s.current_ed_alignment(d));
        assert_ne!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
        // A specified alignment is not measured: 0 sets the side, and 1 clears it.
        let (s, d) = line_and_ellipse([-1.0, 0.0], core::f64::consts::FRAC_PI_2, Some(1));
        assert_eq!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
        let (s, d) = line_and_ellipse([1.0, 0.0], core::f64::consts::FRAC_PI_2, Some(0));
        assert_ne!(s.d_nodes[d].data.flags & flags::MEASURED_SIDE, 0);
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_derivative_d_node::model_satisfied (0x6fb690, slot 259")]
    fn a_base_function_stops_at_an_override_with_no_port() {
        let (s, d) = line_and_ellipse([1.0, 0.0], 0.5, None);
        s.stop_at_override(d, 259);
    }
}
