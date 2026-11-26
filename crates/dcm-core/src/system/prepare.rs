//! The preparation stage of a partition solve (notes sections 26, 27.6, 31, 94.3, 110.2, 110.7, and 113).
//!
//! `DCM2_idimension_system::evaluate` (0x64f570) calls `prepare(1)` (0x6413f0), and the full path of `prepare`
//! calls `initialise_nodes` (0x640540). This module ports these functions for the slice: points, lines, and
//! circles, fixed and free nodes, one partition, and the options that the application does not change.
//!
//! The comments give the condition that makes each call of the original a no-op for the slice.

use d3u::geom::Vec2;

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::list::nodes_of;

/// The factor 0.2 of the linear accuracy of the partition constructor (the double at 0xb89f20).
const ACCURACY_FACTOR: f64 = 0.2;
/// The factor 5.0 of `initialise_accuracies` (the double at 0xb8fa10).
const BOX_FACTOR: f64 = 5.0;

/// `minsd a, b`: `a` if `a < b`, else `b`. A NaN operand gives `b`.
#[must_use]
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// `maxsd a, b`: `a` if `a > b`, else `b`. A NaN operand gives `b`.
#[must_use]
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// An axis-aligned box: `D3U_box2` (xmin +0, xmax +8, ymin +16, ymax +24, the set byte +32).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Box2 {
    /// The minimum x (+0)
    pub xmin: f64,
    /// The maximum x (+8)
    pub xmax: f64,
    /// The minimum y (+16)
    pub ymin: f64,
    /// The maximum y (+24)
    pub ymax: f64,
    /// The set byte (+32): `add` sets it
    pub set: bool,
}

impl Box2 {
    /// The box of `unset_box` (0xb5a1e0): the 32 bytes at 0xbaad70 give (1e6, −1e6, 1e6, −1e6).
    pub const UNSET: Self = Self {
        xmin: 1.0e6,
        xmax: -1.0e6,
        ymin: 1.0e6,
        ymax: -1.0e6,
        set: false,
    };

    /// `D3U_box2::unset_box()` (0xb5a1e0).
    pub fn unset(&mut self) {
        *self = Self::UNSET;
    }

    /// `D3U_box2::add(const D3U_vec2 &)` (0xb5a360): the set byte, then `minsd` and `maxsd` with the point as the
    /// second operand. Thus a NaN coordinate of the box becomes the coordinate of the next point.
    pub fn add(&mut self, p: Vec2) {
        self.set = true;
        self.xmin = minsd(self.xmin, p.x);
        self.ymin = minsd(self.ymin, p.y);
        self.xmax = maxsd(self.xmax, p.x);
        self.ymax = maxsd(self.ymax, p.y);
    }

    /// `D3U_box2::max_side()` (0xb5a610): `maxsd(xmax − xmin, ymax − ymin)`.
    #[must_use]
    pub fn max_side(&self) -> f64 {
        maxsd(self.xmax - self.xmin, self.ymax - self.ymin)
    }
}

impl<F: Application> System<F> {
    /// Apply the transform of the apply-transforms state to a position: the `value(true)` reads of the point
    /// (0x5b7620), the line base point (0x5b76c0), and the circle centre (0x5b7750), through
    /// `DCM2_geometry::apply_transform_to` (0x5b6f50).
    ///
    /// The state 0 gives the cached position. Else the read of `DCM2_geometry::transform` applies with the
    /// tolerance E (manager globals +104), unless it is exactly the identity. The "no cache" switch (manager
    /// globals byte +146) is 0, thus the frustum path does not occur.
    ///
    /// # Panics
    ///
    /// For an exact identity rotation and translation with a scale that is not the identity (slot 15 of the
    /// scale object, task B.5).
    fn transformed_position(&self, g: Id<GNode>, p: Vec2) -> Vec2 {
        let state = self.globals.apply_state;
        if state.0 == 0 {
            return p;
        }
        let r = &self.globals.resolutions;
        let t = self.g_nodes[g].geometry.slots.read(state, r.angular, r.relative);
        let exact = t.c == 1.0 && t.s == 0.0 && t.offset_1 == 0.0 && t.offset_2 == 0.0 && t.tx == 0.0 && t.ty == 0.0;
        if exact {
            assert!(
                t.scale.kind() == 0,
                "the identity test of a scale (slot 15) comes with task B.5"
            );
            return p;
        }
        t.apply_with_tolerance(p, r.relative)
    }

    /// Apply the offset 1 of the transform of the apply-transforms state to a radius: `DCM2_circle::circle_radius(true)`
    /// (0x5b8b40) and `DCM2_geometry::apply_tr_offset_1_to` (0x5b86d0). A nonzero offset adds to the radius.
    fn transformed_radius(&self, g: Id<GNode>, radius: f64) -> f64 {
        let state = self.globals.apply_state;
        if state.0 == 0 {
            return radius;
        }
        let r = &self.globals.resolutions;
        let t = self.g_nodes[g].geometry.slots.read(state, r.angular, r.relative);
        if t.offset_1 != 0.0 { t.offset_1 + radius } else { radius }
    }

    /// Add the geometry of one node to a box: `DCM2_g_node::box_geometry(box, true)` (slot 251, 0x591a40) and
    /// `DCM2_gm_box` (0x5bf330).
    ///
    /// A point adds slot 50 (`point_value(true)`). A line adds slot 51 (`line_base_point(true)`). A circle adds
    /// centre + (r, r), then centre − (r, r), with slot 53 and slot 54. A node that is not a geometry adds nothing.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, or a circle (tasks B.3, B.4, and B.5).
    fn box_node(&self, g: Id<GNode>, b: &mut Box2) {
        let geometry = &self.g_nodes[g].geometry;
        if geometry.is_not_geometry() {
            return;
        }
        match geometry.cached {
            Some(GeometryValue::Point { position }) => b.add(self.transformed_position(g, position)),
            Some(GeometryValue::Line { point, .. }) => b.add(self.transformed_position(g, point)),
            Some(GeometryValue::Circle { centre, radius }) => {
                let c = self.transformed_position(g, centre);
                let r = self.transformed_radius(g, radius);
                b.add(Vec2::new(c.x + r, c.y + r));
                b.add(Vec2::new(c.x - r, c.y - r));
            }
            None => panic!(
                "the box of the geometry type {} comes with tasks B.3, B.4, and B.5",
                geometry.kind.0
            ),
        }
    }

    /// `DCM2_g_node_list::box_geometry(box, true)` (0x72c080) on the unknown list of a partition, from the head.
    /// O(n).
    ///
    /// A node for which slot 55 (`system(false)`) is true adds nothing: for the slice, an internal geometry. A
    /// geometry node of the slice has no member list (slot 26 `glist` gives null), thus no recursion occurs.
    fn box_geometry(&self, p: Id<super::Partition>, b: &mut Box2) {
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if !self.g_nodes[g].geometry.internal {
                self.box_node(g, b);
            }
        }
    }

    /// `DCM2_idimension_system::initialise_accuracies(bool)` (0x63bce0): the linear accuracy (g2 globals +88) and
    /// the incremental accuracy (g2 globals +96) from the model box. The argument has no effect. O(n).
    ///
    /// The box gets the origin, then the geometry of the unknown list. With L, A, and E of the manager globals:
    ///
    /// - An empty box: +88 = ((E·L)·0.2)/A and +96 = +88.
    /// - Else, with m = `max_side`: if m > L, +88 = (m·E)·5.0. Then +96 = +88 if (L/A) > m·5.0, else (L/A)·E.
    /// - If m ≤ L or m is NaN, the two values do not change. They keep the values of the previous solve.
    ///
    /// The decompiled text loses the result of `max_side`. This port follows the disassembly (0x63bd90 thru
    /// 0x63be07).
    pub fn initialise_accuracies(&mut self, p: Id<super::Partition>) {
        let mut b = self.globals.model_box;
        b.unset();
        b.add(Vec2::ZERO);
        self.box_geometry(p, &mut b);
        self.globals.model_box = b;
        let r = self.globals.resolutions;
        if !b.set {
            self.globals.linear_accuracy = ((r.relative * r.linear) * ACCURACY_FACTOR) / r.angular;
            self.globals.incremental_accuracy = self.globals.linear_accuracy;
            return;
        }
        let m = b.max_side();
        if m > r.linear {
            self.globals.linear_accuracy = (m * r.relative) * BOX_FACTOR;
            let ratio = r.linear / r.angular;
            self.globals.incremental_accuracy = if crate::branch::jbe(ratio, m * BOX_FACTOR) {
                ratio * r.relative
            } else {
                self.globals.linear_accuracy
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    fn system(shapes: &[(usize, Shape)]) -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for &(a, _) in shapes {
            s.add_g(AppPtr::from_addr(a)).expect("a geometry");
        }
        s.app.take_log();
        s
    }

    #[test]
    fn the_box_uses_minsd_and_maxsd() {
        let mut b = Box2::UNSET;
        assert_eq!(b.max_side(), -2.0e6);
        b.add(Vec2::new(f64::NAN, 1.0));
        assert!(b.set && b.xmin.is_nan() && b.xmax.is_nan());
        // The next point replaces the NaN, because minsd and maxsd give the second operand.
        b.add(Vec2::new(5.0, -2.0));
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax), (5.0, 5.0, -2.0, 1.0));
        assert_eq!(b.max_side(), 3.0);
        // max_side gives the second operand for a NaN extent.
        b.xmax = f64::NAN;
        assert_eq!(b.max_side(), 3.0);
        b.unset();
        assert_eq!(b, Box2::UNSET);
    }

    #[test]
    fn a_box_of_100_gives_the_test_vector_of_the_notes() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([100.0, 50.0]))]);
        let main = s.main;
        s.globals.apply_state = ApplyState(1);
        s.initialise_accuracies(main);
        assert_eq!(s.globals.model_box.max_side(), 100.0);
        assert_eq!(s.globals.linear_accuracy.to_bits(), 0x3D73_8800_0000_0000);
        assert_eq!(s.globals.linear_accuracy, 1.110_223_024_625_156_5e-12);
        // L/A is approximately 1000, more than 500: +96 = +88.
        assert_eq!(s.globals.incremental_accuracy, s.globals.linear_accuracy);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_large_box_gives_the_incremental_accuracy_of_l_over_a() {
        let mut s = system(&[
            (1, Shape::Circle([1000.0, 0.0], 10.0)),
            (2, Shape::Line([-5.0, 3.0], [1.0, 0.0])),
        ]);
        let main = s.main;
        s.initialise_accuracies(main);
        let b = s.globals.model_box;
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax), (-5.0, 1010.0, -10.0, 10.0));
        let r = s.globals.resolutions;
        assert_eq!(s.globals.linear_accuracy, (1015.0 * r.relative) * 5.0);
        assert_eq!(s.globals.incremental_accuracy, (r.linear / r.angular) * r.relative);
    }

    #[test]
    fn a_small_box_keeps_the_previous_accuracies() {
        let mut s = system(&[(1, Shape::Point([1.0e-9, 0.0]))]);
        let main = s.main;
        s.globals.linear_accuracy = 3.0;
        s.globals.incremental_accuracy = 4.0;
        s.initialise_accuracies(main);
        assert_eq!((s.globals.linear_accuracy, s.globals.incremental_accuracy), (3.0, 4.0));
        // A NaN side also keeps them: the point (0, NaN) gives a NaN y side, and maxsd gives that NaN.
        let g = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown)[0];
        s.g_nodes[g].geometry.cached = Some(GeometryValue::Point {
            position: Vec2::new(0.0, f64::NAN),
        });
        s.initialise_accuracies(main);
        assert!(s.globals.model_box.max_side().is_nan());
        assert_eq!((s.globals.linear_accuracy, s.globals.incremental_accuracy), (3.0, 4.0));
    }

    #[test]
    fn the_state_1_reads_slot_0_and_an_internal_geometry_adds_nothing() {
        let mut s = system(&[(1, Shape::Point([10.0, 0.0])), (2, Shape::Point([300.0, 0.0]))]);
        let main = s.main;
        let ids = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        s.globals.apply_state = ApplyState(1);
        s.g_nodes[ids[1]].geometry.slots.slots[0].set_translation(Vec2::new(0.0, 20.0));
        s.g_nodes[ids[0]].geometry.internal = true;
        s.initialise_accuracies(main);
        let b = s.globals.model_box;
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax), (0.0, 10.0, 0.0, 20.0));
        // The state 0 reads the cached position.
        s.globals.apply_state = ApplyState(0);
        s.initialise_accuracies(main);
        assert_eq!(s.globals.model_box.ymax, 0.0);
    }
}
