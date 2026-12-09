//! The circle root of a d node: `DCM2_d_node::set_circle_root` (0x407160) and the measured root of its dimension
//! data, `DCM2_dimension_data::dm_circle_root` (0x2b77f0) with `measured_circle_root` (0x2b7070).
//!
//! A d node keeps two roots: +240 (`circle_root(0)`) and +244 (`circle_root(1)`). The loader of a bond reads +244
//! for the effective value and the root of the bond, and +240 for the circle root of the bond. `activate(true)`
//! (0x414b30) calls `set_circle_root` after it clears the root lock. `add_d` and `DCM2_d_node::initialise`
//! (0x414740) call `activate(true)`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::compute::ln_projected_point;
use super::nodes::DNode;
use crate::construct::bond::effective_type;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::measure::roots::{CircleRoot, LineRoot};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The type bits of a circle and a fixed-radius circle (`R1` and `R2` of `measured_circle_root`).
const RADIUS_TYPE_BITS: u32 = 0x404;

/// Return `true` if the geometry has a radius: a type bit of 0x404.
fn has_radius(g: &BondGeometry) -> bool {
    g.type_bit() & RADIUS_TYPE_BITS != 0
}

/// Write `value` into a root slot of a d node, unless the root lock holds a different value. Return the value that
/// the slot holds after the write.
///
/// This is the pattern of `set_circle_root` after each root: "if the lock is clear or +244 = v, then +244 = v,
/// else v = +244" (for example 0x4072ee to 0x407308, and 0x40737a to 0x407392).
pub(super) fn write_unless_locked(locked: bool, slot: &mut i32, value: i32) -> i32 {
    if !locked || *slot == value {
        *slot = value;
    }
    *slot
}

/// Return the point that `DCM2_gm_turning_point` (0x5cf0e0) gives to the end with no radius, for the minimum-distance
/// branch of `measured_circle_root`. `own` is that end, and `circle` the other end, which has a radius.
///
/// - A point (`point_turning_point`, 0x5cf2e0, then `circle_turning_point`, 0x5ce3b0, at its last branch): the point.
/// - A line (`circle_turning_point` at 0x5ceb55 to 0x5ceba9): with c the centre, b the base point, and d the
///   direction of the line, the projection of c onto the line if `|(c − b) × d| > L`. Else c. The compare is
///   `comisd` with `ja`, thus a NaN gives c.
///
/// `DCM2_gm_near_point` (0x5ccef0) runs before the turning point, but the turning point writes the help point of
/// this end again in each of these two cases. For a line with c nearer than L, the two functions read the direction
/// one more time each (measured with `gdb` in the feat session of the seed 1747). The help point keeps the vector without a change
/// (`DCM2_help_point::new_vector`, then `vector(true)`): an assumption, because the inner object of the help point is
/// not read.
///
/// # Panics
///
/// For a curve (task B.3) and for a circular pattern (task B.4).
fn turning_point(own: &BondGeometry, circle: &BondGeometry, view: &ViewContext, linear: f64) -> Vec2 {
    match own.kind {
        GeometryKind::POINT => own.value(view),
        GeometryKind::LINE => {
            let c = circle.value(view);
            // The reads before the turning point, whose results the turning point writes again: the value of the
            // line in `measured_circle_root` (slot 169), the value in `DCM2_dim_end::dm_help_point`, and
            // `DCM2_ln_projected_point` in `circle_near_point` of `DCM2_gm_near_point`. A part child calls the
            // application at each read (measured with `gdb` in the wide model of the seed 2029, size 30).
            let _ = own.value(view);
            let _ = own.value(view);
            // `circle_near_point` (0x5cdca0, the case 1) reads the direction of the line only if the projection of c
            // is nearer than L to c (`comisd` with `jbe` to the far branch: a NaN reads it).
            let near = ln_projected_point(c, own, view);
            if !crate::branch::jbe(linear, (near - c).length()) {
                let _ = own.line_direction(view, true, true);
            }
            let d = own.line_direction(view, true, true);
            let b = own.line_base_point(view);
            if (c - b).cross(d).abs() > linear {
                ln_projected_point(c, own, view)
            } else {
                // The near branch of `circle_turning_point` (0x5ce3b0) reads the direction again for the turning
                // point of the circle.
                let _ = own.line_direction(view, true, true);
                c
            }
        }
        kind => panic!(
            "the turning point of a geometry of type {kind} and a circle (DCM2_gm_turning_point, 0x5cf0e0) comes with \
             tasks B.3 and B.4"
        ),
    }
}

/// Return the measured root of two geometries with no help point: `DCM2_dimension_data::measured_circle_root(g1, g2,
/// second)` (0x2b7070, notes sections 98.2 and 100.5). O(1).
///
/// The result is 0 if neither geometry has a radius. Else p1 and p2 are the centres of the ends with a radius, and
/// the turning points of the other ends (`DCM2_gm_turning_point`). r1 and r2 are the radii, or 0.0. The root is
/// [`CircleRoot::minimum_distance`] of `|p1 − p2|` (the scaled length), r1, r2, and the linear resolution L.
///
/// # Panics
///
/// For a geometry that is not a point, a line, or a circle (tasks B.3 and B.4).
#[must_use]
pub fn measured_circle_root(g1: &BondGeometry, g2: &BondGeometry, view: &ViewContext, linear: f64) -> CircleRoot {
    let (radius1, radius2) = (has_radius(g1), has_radius(g2));
    if !radius1 && !radius2 {
        return CircleRoot(0);
    }
    let r1 = if radius1 { g1.radius(view) } else { 0.0 };
    let r2 = if radius2 { g2.radius(view) } else { 0.0 };
    let p1 = if radius1 {
        g1.value(view)
    } else {
        turning_point(g1, g2, view, linear)
    };
    let p2 = if radius2 {
        g2.value(view)
    } else {
        turning_point(g2, g1, view, linear)
    };
    CircleRoot::minimum_distance((p1 - p2).length(), r1, r2, linear)
}

impl<F: Application> System<F> {
    /// The root steps of `DCM2_d_node::activate(true)` (0x414b30, from 0x414bd5): the root lock goes, then
    /// `set_root_number(0)` ([`Self::set_root_number`]), `set_circle_root`, and `reset_chirality`. O(1).
    pub(crate) fn activate_roots(&mut self, d: Id<DNode>) {
        self.d_nodes[d].data.flags &= !crate::model::dimension::flags::ROOT_LOCK;
        self.set_root_number(d);
        self.set_circle_root(d);
        self.reset_chirality(d);
    }

    /// `DCM2_d_node::reset_chirality()` (0x405e60) of a plain d node: the dimension flags 0x2000, 0x4000, and 0x8000
    /// go, then `DCM2_dynamic_root_update` ([`Self::d_dynamic_root_update`]). O(1).
    ///
    /// A directed distance follows the chain at +272 to its last node and calls slot 80 (`directed_d_node`), which
    /// gives null for a plain d node (0x2874b0). With no chain, that step does nothing.
    ///
    /// # Panics
    ///
    /// For a d node with a directed d node at +272 (the module `directed`): slot 80 of the directed d node (0x416d90)
    /// comes with task B.4 (part p).
    pub(crate) fn reset_chirality(&mut self, d: Id<DNode>) {
        assert!(
            self.directed_d_node_of(d).is_none(),
            "reset_chirality (0x405e60) of a d node with a directed d node (slot 80, 0x416d90) comes with task B.4 \
             (part p)"
        );
        self.d_nodes[d].data.flags &= !0xE000;
        self.d_dynamic_root_update(d);
    }

    /// Return the value of a geometry for `DCM2_dm_effective_value` (0x38b0f0): the cached value, with the radius of
    /// a circle in the present view.
    ///
    /// The effective value reads the type (+24), the type bit (+28), and `circle_radius(true)` (slot 54) of each
    /// geometry. Slot 54 adds offset 1 of the present state, thus a radius that `apply_internal` changed counts. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry has no cached value.
    #[must_use]
    pub fn value_in_view(&self, g: Id<super::nodes::GNode>) -> GeometryValue {
        let geometry = self.bond_geometry(g);
        match geometry.value {
            GeometryValue::Circle { centre, .. } if has_radius(&geometry) => GeometryValue::Circle {
                centre,
                radius: geometry.radius(&self.bond_globals().view),
            },
            value => value,
        }
    }

    /// Return the measured root of a d node: `DCM2_dimension_data::dm_circle_root(second)` (0x2b77f0). The geometries
    /// are the geometries of the two ends, and `second` exchanges them. O(1).
    ///
    /// Two geometries with no radius give the root 0 before the help points (`measured_circle_root` tests the type bits
    /// 0x404 first), also for an end with a help point, for example a point and an ellipse. An ellipse, an offset
    /// ellipse, a spline, a parametric curve, or a conic and a circle get
    /// [`crate::measure::help_root::measured_curve_circle_root`], with or without a help point. Other d nodes with a
    /// help point get [`crate::measure::help_root::measured_circle_root_with_help`].
    ///
    /// # Panics
    ///
    /// For the panics of the two functions.
    #[must_use]
    pub fn dm_circle_root(&self, d: Id<DNode>, second: bool) -> CircleRoot {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        let (mut g1, mut g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let radius = |g| self.geometry(g).type_bit & RADIUS_TYPE_BITS != 0;
        if !radius(g1) && !radius(g2) {
            return CircleRoot(0);
        }
        if second {
            (g1, g2) = (g2, g1);
        }
        let globals = self.bond_globals();
        let curve = |g| {
            matches!(
                self.geometry(g).kind,
                GeometryKind::ELLIPSE
                    | GeometryKind::OFFSET_ELLIPSE
                    | GeometryKind::SPLINE
                    | GeometryKind::PARAMETRIC
                    | GeometryKind::CONIC
            )
        };
        if curve(g1) || curve(g2) {
            return crate::measure::help_root::measured_curve_circle_root(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                &node.data,
                second,
                &globals,
            );
        }
        if node.data.help_points != [false, false] {
            return crate::measure::help_root::measured_circle_root_with_help(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                &node.data,
                second,
                &globals,
            );
        }
        measured_circle_root(
            &self.bond_geometry(g1),
            &self.bond_geometry(g2),
            &globals.view,
            globals.linear,
        )
    }

    /// Write the circle roots of a d node: `DCM2_d_node::set_circle_root()` (0x407160). O(1).
    ///
    /// The root lock is bit 7 of dimension data byte +122. A root goes into +244 only if the lock is clear, or if +244
    /// already holds that root. The paths:
    ///
    /// 1. +244 becomes 0, unless the lock holds a value that is not 0.
    /// 2. With +296 bit 2 (a shared offset tree): the root is 1 with +284 bit 3, else 0.
    /// 3. A line root (`DCM2_dm_line_line_root` of the two geometries): with +284 bit 3, for two lines with the
    ///    effective type 0, and for the type 6 with +296 bit 0 and a first geometry of the types 3 to 6.
    /// 4. The measured root ([`Self::dm_circle_root`]) for the types 0 and 7, and for the type 6 with +296 bit 0
    ///    clear. The other types return here and do not write +240.
    /// 5. If the byte g2 globals +138 is set, +240 gets the root, and +244 gets it again with the lock rule.
    ///
    /// The corrections for two concentric geometries (0x4074e0 to 0x40760f and 0x4073a0 to 0x407456) need the type
    /// 0 and an equal handler at +288. The port makes no equal handler (`make_equal`, 0x405250), thus they do not
    /// apply.
    ///
    /// Slot 82 (`renormalised`) comes before the type test of step 4: it is `false` for a plain d node (the base
    /// function 0x3fe240), and `true` for a `DCM2_renormalise_d_node` (0x3fe3a0, read from its vtable with `gdb`). Thus
    /// a renormalised d node that is not on the line root path keeps the +244 of step 1 (`LABEL_28`), and step 5
    /// writes it. Measured with `gdb` in the CAD model of the seed 17506 (size 30): the renormalised DISTANCE of a line
    /// and a circle that `activate` makes in a drag keeps +240 = +244 = 0.
    pub fn set_circle_root(&mut self, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        let locked = node.data.root_locked();
        let line_bit = (node.properties >> 3) & 1 != 0;
        let flags = node.flags;
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let roots = &mut self.d_nodes[d].circle_roots;
        if !locked || roots[1] == 0 {
            roots[1] = 0;
        }
        let root = if flags & 4 != 0 {
            // 0x4071ce to 0x407236 and 0x407340 to 0x40734e.
            Some(write_unless_locked(locked, &mut roots[1], i32::from(line_bit)))
        } else {
            self.circle_root_without_offset_tree(d, line_bit, locked, (g1, g2))
        };
        let Some(root) = root else {
            return;
        };
        if self.globals.root_writes {
            let roots = &mut self.d_nodes[d].circle_roots;
            roots[0] = root;
            write_unless_locked(locked, &mut roots[1], root);
        }
    }

    /// The part of [`Self::set_circle_root`] with +296 bit 2 clear (0x407280 to 0x407456). The result is the root
    /// of step 5, or `None` for a return with no write of +240.
    fn circle_root_without_offset_tree(
        &mut self,
        d: Id<DNode>,
        line_bit: bool,
        locked: bool,
        (g1, g2): (Id<super::nodes::GNode>, Id<super::nodes::GNode>),
    ) -> Option<i32> {
        // The kinds come first: a star d node has the star g node (no geometry value) at its second end, and its
        // type returns before a read of the values.
        let (kind1, kind2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let node = &self.d_nodes[d];
        let two_lines = kind1 == GeometryKind::LINE && kind2 == GeometryKind::LINE;
        let mut line_root = line_bit || (two_lines && effective_type(node.data.kind) == ConstraintKind::DISTANCE);
        if !line_root && self.split_nodes.renormalised.contains_key(&d) {
            return Some(node.circle_roots[1]);
        }
        if !line_root {
            match node.kind.0 {
                0 | 7 => {}
                6 if node.flags & 1 == 0 => {}
                // `sub eax, 3` with `cmp eax, 3` and `jbe` (0x4074c4 to 0x4074cd): the types 3 to 6.
                6 if (kind1.0.wrapping_sub(3) as u32) <= 3 => line_root = true,
                _ => return None,
            }
        }
        if line_root {
            let (geometry1, geometry2) = (self.bond_geometry(g1), self.bond_geometry(g2));
            let view = self.bond_globals().view;
            let root = LineRoot::measure(
                geometry1.direction(&view),
                geometry2.direction(&view),
                self.globals.resolutions.angular,
            );
            return Some(write_unless_locked(
                locked,
                &mut self.d_nodes[d].circle_roots[1],
                root.0,
            ));
        }
        let root = self.dm_circle_root(d, false);
        Some(write_unless_locked(
            locked,
            &mut self.d_nodes[d].circle_roots[1],
            root.0,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::view::ApplyState;

    const L: f64 = 1.0e-8;

    fn view() -> ViewContext {
        ViewContext {
            state: ApplyState(0),
            angular: 1.0e-11,
            epsilon: 1.0e-14,
            renorm: false,
        }
    }

    fn point(x: f64, y: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(x, y),
            },
        )
    }

    fn line(p: [f64; 2], d: [f64; 2]) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(p[0], p[1]),
                direction: Vec2::new(d[0], d[1]),
            },
        )
    }

    fn circle(x: f64, y: f64, r: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::CIRCLE,
            GeometryValue::Circle {
                centre: Vec2::new(x, y),
                radius: r,
            },
        )
    }

    #[test]
    fn the_measured_root_of_points_and_circles_uses_the_centres() {
        let v = view();
        // Two circles that do not touch, and one inside the other.
        assert_eq!(
            measured_circle_root(&circle(0.0, 0.0, 1.0), &circle(3.0, 0.0, 1.0), &v, L),
            CircleRoot(1)
        );
        assert_eq!(
            measured_circle_root(&circle(0.0, 0.0, 1.0), &circle(0.5, 0.0, 0.2), &v, L),
            CircleRoot(5)
        );
        // A point on a circle: d = r, and r > (0 + r) − L gives 1.
        assert_eq!(
            measured_circle_root(&point(2.0, 0.0), &circle(0.0, 0.0, 2.0), &v, L),
            CircleRoot(1)
        );
        // A point at the centre of a circle.
        assert_eq!(
            measured_circle_root(&circle(1.0, 1.0, 2.0), &point(1.0, 1.0), &v, L),
            CircleRoot(5)
        );
        // No radius: 0.
        assert_eq!(
            measured_circle_root(&point(0.0, 0.0), &line([0.0, 0.0], [1.0, 0.0]), &v, L),
            CircleRoot(0)
        );
    }

    #[test]
    fn the_measured_root_of_a_line_and_a_circle_uses_the_projected_centre() {
        let v = view();
        let x_axis = line([5.0, 0.0], [1.0, 0.0]);
        // The line does not cut the circle: d = 1.2 > r − L.
        assert_eq!(
            measured_circle_root(&circle(0.0, 1.2, 1.0), &x_axis, &v, L),
            CircleRoot(1)
        );
        // The line cuts the circle: d = 0.5 <= |0 − r| − L, and r1 = 0 <= r2 gives 6.
        assert_eq!(
            measured_circle_root(&x_axis, &circle(0.0, 0.5, 1.0), &v, L),
            CircleRoot(6)
        );
        // The centre is on the line: the turning point is the centre, and d = 0.
        assert_eq!(
            turning_point(&x_axis, &circle(3.0, 0.0, 1.0), &v, L),
            Vec2::new(3.0, 0.0)
        );
        assert_eq!(
            turning_point(&x_axis, &circle(3.0, 2.0, 1.0), &v, L),
            Vec2::new(3.0, 0.0)
        );
    }

    #[test]
    #[should_panic(expected = "comes with tasks B.3 and B.4")]
    fn the_turning_point_of_an_ellipse_stops() {
        let ellipse = BondGeometry::new(GeometryKind::ELLIPSE, GeometryValue::Point { position: Vec2::ZERO });
        let _ = turning_point(&ellipse, &circle(0.0, 0.0, 1.0), &view(), L);
    }

    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// Add two geometries and one constraint between them, and return the system and the d node.
    fn constrained(a: Shape, b: Shape, kind: DType) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([(1, a), (2, b)]);
        app.dimensions.insert(9, (kind, 2.0));
        let mut s = System::new(app, L, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a geometry");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a geometry");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a constraint");
        (s, d)
    }

    #[test]
    fn add_d_writes_the_measured_root_into_the_two_circle_roots() {
        let circle = Shape::Circle([0.0, 0.0], 2.0);
        let (s, d) = constrained(Shape::Point([5.0, 1.0]), circle, DType::Distance);
        assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
        // The point at the centre: 5 + [0 <= 2].
        let (s, d) = constrained(Shape::Point([0.0, 0.0]), circle, DType::Distance);
        assert_eq!(s.d_nodes[d].circle_roots, [6, 6]);
    }

    /// `add_d` runs `DCM2_dynamic_root_update` (through `reset_chirality`). For a tangent of a circle and a line, it
    /// gets to `DCM2_dimension_root_changed` and `DCM2_adjust_roots_for_swapped_centres`. A minimum-distance root does
    /// not change there.
    #[test]
    fn add_d_of_a_circle_and_a_line_keeps_the_minimum_distance_root() {
        let line = Shape::Line([0.0, 0.0], [1.0, 0.0]);
        let (s, d) = constrained(Shape::Circle([0.0, 1.2], 1.0), line, DType::Tangent);
        assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
        let (s, d) = constrained(line, Shape::Circle([0.0, -1.2], 1.0), DType::Tangent);
        assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
    }

    #[test]
    fn two_lines_get_a_line_root_and_a_concentric_constraint_gets_none() {
        let x = Shape::Line([0.0, 0.0], [1.0, 0.0]);
        let (s, d) = constrained(x, Shape::Line([0.0, 1.0], [1.0, 0.1]), DType::Parallel);
        assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
        let (s, d) = constrained(x, Shape::Line([0.0, 1.0], [-1.0, 0.1]), DType::Distance);
        assert_eq!(s.d_nodes[d].circle_roots, [2, 2]);
        let (s, d) = constrained(
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Circle([0.1, 0.0], 2.0),
            DType::Concentric,
        );
        assert_eq!(s.d_nodes[d].circle_roots, [0, 0]);
    }

    #[test]
    fn the_root_lock_keeps_a_different_root_in_set_circle_root() {
        let (mut s, d) = constrained(
            Shape::Point([5.0, 1.0]),
            Shape::Circle([0.0, 0.0], 2.0),
            DType::Distance,
        );
        s.d_nodes[d].data.flags |= crate::model::dimension::flags::ROOT_LOCK | 0xE000;
        s.d_nodes[d].circle_roots = [0, 3];
        s.set_circle_root(d);
        assert_eq!(s.d_nodes[d].circle_roots, [3, 3]);
        // `activate_roots` removes the lock and the chirality bits first.
        s.activate_roots(d);
        assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
        assert_eq!(s.d_nodes[d].data.flags & 0x80_E000, 0);
        assert_eq!(s.dm_circle_root(d, true), CircleRoot(1));
    }

    #[test]
    fn a_shared_offset_tree_gives_the_root_of_the_line_bit() {
        let (mut s, d) = constrained(
            Shape::Point([5.0, 1.0]),
            Shape::Circle([0.0, 0.0], 2.0),
            DType::Distance,
        );
        s.d_nodes[d].flags |= 4;
        s.set_circle_root(d);
        assert_eq!(s.d_nodes[d].circle_roots, [0, 0]);
        s.d_nodes[d].properties |= 8;
        s.set_circle_root(d);
        assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
    }

    #[test]
    fn the_value_in_view_has_the_radius_with_offset_1() {
        let (mut s, d) = constrained(
            Shape::Point([5.0, 1.0]),
            Shape::Circle([0.0, 0.0], 2.0),
            DType::Distance,
        );
        let c = s.bonds[s.d_nodes[d].bonds[1]].g_node;
        s.globals.apply_state = ApplyState(4);
        s.then_offset_1(c, -0.5);
        let GeometryValue::Circle { radius, .. } = s.value_in_view(c) else {
            panic!("a circle gives a circle value");
        };
        assert_eq!(radius, 1.5);
    }

    #[test]
    fn the_lock_keeps_a_different_root() {
        let mut slot = 3;
        assert_eq!(write_unless_locked(true, &mut slot, 5), 3);
        assert_eq!(write_unless_locked(true, &mut slot, 3), 3);
        assert_eq!(write_unless_locked(false, &mut slot, 5), 5);
        assert_eq!(slot, 5);
    }
}
