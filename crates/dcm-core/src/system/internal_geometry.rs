//! The update of the internal geometry after a solve (task K.5, part h): `DCM2_g_node::update_internal_geometry`
//! (g node slot 204, 0x5edfd0) and `update_system_geometry` (geometry slot 42) of a point (0x5b78a0) and a line
//! (0x5bd590).
//!
//! `output_all_transforms` (0x634db0) calls slot 204 of each node of the unknown, the resolved, and the unresolved
//! list, before the apply-transforms state becomes 0. An application geometry gets no callback here. An internal
//! point or line (a drag partner or a concentric point) writes its value in the present state into its cache. Thus
//! the next solve starts from the position of the last solve.
//!
//! Measured in `c8_arc` with a watchpoint on the cache (+392) of the point partner of the dragged point: only
//! `DCM2_point::update_system_geometry` writes it. The first drag gives (0.10017789638415614, 2.6677636943689627),
//! the second drag (0.20017789638415612, 2.3677636943689624), and the undo (0.40017789638415613, 2.4677636943689625).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;

impl<F: Application> System<F> {
    /// `DCM2_g_node::update_internal_geometry()` (g node slot 204): the base form (0x5edfd0), and the form of a
    /// pattern node (0x79d9a0, [`Self::update_pattern_internal_geometry`]). O(1).
    ///
    /// The base form:
    ///
    /// 1. Slot 113 (`angle_only`, 0x5f59d0) and slot 48 (`parent`, 0x269a90) read the split data (+112). With no
    ///    split data, the two give no `DCM2_geometry::update_transforms` (0x5bc0b0). That function copies the five
    ///    slots of geometry slot 177 (`original`), which is the geometry itself for a geometry that is not a copy.
    /// 2. A geometry that is not a geometry (a bit of 0xA703800 in the type bit), or that has frustum bits (+32, an
    ///    application geometry), stops. The types 16, 17, and 25 do not stop, but these are pattern nodes.
    /// 3. Geometry slot 42 (`update_system_geometry`) of an internal geometry: [`Self::update_system_geometry`].
    ///
    /// The other internal nodes of the port (the stars, the chains, the variables, the sets, and the numeric nodes)
    /// have the types 13, 15, 22, and 23. These types have a bit of 0xA703800, thus the base form stops for them at
    /// the step 2. The variable nodes, the clone nodes, and the ic nodes of the original have their own slot 204
    /// (0xb7dff0, 0x2f5720, and 0x620dd0), which the port does not read.
    ///
    /// # Panics
    ///
    /// For a split child ([`GNode::original`]) that is not an angular child: `update_transforms` with a fixed parent or
    /// `angle_only` comes with task K.5. Also where [`Self::update_system_geometry`] panics. An angular child uses
    /// [`Self::angular_update_internal_geometry`].
    pub(crate) fn update_internal_geometry(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].pattern.is_some() {
            self.update_pattern_internal_geometry(g);
            return;
        }
        if self.g_nodes[g].pattern_2d.is_some() {
            self.update_pattern_2d_internal_geometry(g);
            return;
        }
        if self.g_nodes[g].angular.is_some() {
            self.angular_update_internal_geometry(g);
            return;
        }
        assert!(
            self.g_nodes[g].original.is_none(),
            "update_internal_geometry (0x5edfd0) of a split child (update_transforms, 0x5bc0b0) comes with task K.5"
        );
        let geometry = self.geometry(g);
        if geometry.is_not_geometry() || !geometry.internal {
            return;
        }
        self.update_system_geometry(g);
    }

    /// `update_system_geometry()` (geometry slot 42) of an internal geometry with no frustum bits: the cache gets the
    /// value in the present state. O(1).
    ///
    /// - A point (`DCM2_point`, 0x5b78a0): the position (+392) becomes `point_value(true)`. In the state 0 the value
    ///   does not change. Else `apply_transform_to` (0x5b6f50) moves it.
    /// - A line (`DCM2_line`, 0x5bd590): the base point (+424, `set_fbase_point`, 0x5bd500) becomes
    ///   `line_base_point(true)`, as the point. Then the direction (+440) becomes slot 52 with `(true, !byte26)`. The
    ///   port takes the g2 globals byte +26 as 0, thus the direction is normalised.
    ///
    /// The branch with the manager globals byte +146 (the PGM interface) needs frustum bits, thus an internal
    /// geometry does not take it.
    ///
    /// # Panics
    ///
    /// For the other types: a circle (`DCM2_circle`, 0x5b90c0) and the curves come with task K.5.
    pub fn update_system_geometry(&mut self, g: Id<GNode>) {
        let view = self.bond_globals().view;
        let source = self.bond_geometry(g);
        let value = match source.kind {
            GeometryKind::POINT => GeometryValue::Point {
                position: source.value(&view),
            },
            GeometryKind::LINE => GeometryValue::Line {
                point: source.line_base_point(&view),
                direction: source.line_direction(&view, true, true),
            },
            other => panic!(
                "update_system_geometry (geometry slot 42) of an internal geometry of the type {} comes with task K.5",
                other.0
            ),
        };
        self.geometry_mut(g).cached = Some(value);
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::*;
    use crate::model::transform::Transform2d;
    use crate::model::view::ApplyState;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// A system with the application point 1 at (1.5, 2.5) and the application line 2 through (0, 0) with the
    /// direction (1, 0). Each has drag data with the type 0.
    fn system() -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([1.5, 2.5])), (2, Shape::Line([0.0, 0.0], [1.0, 0.0]))]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let point = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let line = s.add_g(AppPtr::from_addr(2)).expect("a line");
        s.init_drag(point, 0);
        s.init_drag(line, 0);
        (s, [point, line])
    }

    /// The translation by (−0.3, 0.2) in the slot of the state 1.
    fn moved(s: &mut System<TestApp>, g: Id<GNode>) {
        s.globals.apply_state = ApplyState(1);
        let mut t = Transform2d::IDENTITY;
        t.then_translate(Vec2::new(-0.3, 0.2));
        let k = s.globals.apply_state.slot();
        s.geometry_mut(g).slots.slots[k] = t;
    }

    #[test]
    fn an_internal_point_gets_its_moved_position_in_its_cache() {
        let (mut s, [point, _]) = system();
        let partner = s.make_drag_partner(point, GeometryKind::POINT, false);
        moved(&mut s, partner);
        s.update_internal_geometry(partner);
        let expected = Vec2::new(1.5, 2.5) + Vec2::new(-0.3, 0.2);
        assert_eq!(
            s.geometry(partner).cached,
            Some(GeometryValue::Point { position: expected })
        );
        // The state 0 reads no slot, thus the cache does not change.
        s.globals.apply_state = ApplyState(0);
        s.update_internal_geometry(partner);
        assert_eq!(
            s.geometry(partner).cached,
            Some(GeometryValue::Point { position: expected })
        );
    }

    #[test]
    fn an_application_point_keeps_its_cache() {
        let (mut s, [point, _]) = system();
        let before = s.geometry(point).cached;
        moved(&mut s, point);
        s.update_internal_geometry(point);
        assert_eq!(s.geometry(point).cached, before);
    }

    #[test]
    fn an_internal_line_gets_its_moved_base_point_and_its_direction() {
        let (mut s, [_, line]) = system();
        let partner = s.make_drag_partner(line, GeometryKind::LINE, false);
        moved(&mut s, partner);
        s.update_internal_geometry(partner);
        assert_eq!(
            s.geometry(partner).cached,
            Some(GeometryValue::Line {
                point: Vec2::new(-0.3, 0.2),
                direction: Vec2::new(1.0, 0.0),
            })
        );
    }

    #[test]
    #[should_panic(expected = "update_system_geometry (geometry slot 42) of an internal geometry of the type 2")]
    fn an_internal_circle_stops() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let circle = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        s.geometry_mut(circle).internal = true;
        s.update_internal_geometry(circle);
    }
}
