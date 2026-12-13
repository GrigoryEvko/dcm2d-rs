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
use super::nodes::{FixedState, GNode};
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
    /// the step 2. The clone nodes and the ic nodes of the original have their own slot 204 (0x2f5720 and 0x620dd0),
    /// which the port does not read. The public variable nodes use the slot 204 of `DCM2_variable_g_node` (0xb7dff0).
    ///
    /// # Panics
    ///
    /// Where [`Self::update_system_geometry`] and [`Self::split_child_update_internal_geometry`] panic. An angular child uses
    /// [`Self::angular_update_internal_geometry`], and a split child of `make_split_child` uses
    /// [`Self::split_child_update_internal_geometry`].
    pub(crate) fn update_internal_geometry(&mut self, g: Id<GNode>) {
        // Slot 204 of a variable g node (0xb7dff0): an internal `DCM2_variable` (the variables of an arc length) gets
        // `update_system_variable` (0xb7b9f0), which writes the value of the present state as the start value,
        // because the manager globals byte +146 is 0. A public variable of the application does nothing.
        if self.is_public_variable(g) {
            if self.geometry_internal(g) {
                let value = self.public_variable(g).value_in(self.globals.apply_state);
                self.set_start_value(g, value);
            }
            return;
        }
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
        // A position child has the base slots 113 and 48 with no split child data (false and null), and its copy
        // geometry has no frustum bits and a slot 42 with no body: the base form does nothing.
        if self.g_nodes[g].position.is_some() {
            return;
        }
        if let Some(parent) = self.split_parent(g) {
            self.split_child_update_internal_geometry(g, parent);
            return;
        }
        // A radius child (`DCM2_radius_g_node`, constructor 0x35f530) calls the g node constructor (0x5e4ee0) with a10
        // false, thus +112 is a `DCM2_split_parent_data`. Its slot 2 gives no split child data, thus slot 113
        // (`angle_only`, 0x5f59d0) is false, and slot 48 (`parent`) is null: the base form calls no
        // `update_transforms`, as for a node with no parent. Its geometry is a `DCM2_copy_geometry` with no frustum
        // bits, whose slot 42 (vtable 0xdaa5f8, +336) is the base `update_system_geometry` (0x5b0460) with no body.
        if self.g_nodes[g].radius_child() && self.geometry(g).original.is_some() {
            return;
        }
        // 0x5edfd0 tests the bit 0 (`app_frustum`) and then the bit 1 (`pgm_frustum`) of +32: a geometry of the PGM
        // frustum keeps its cache, and the next read asks the profile manager. The pgm seed 2195: the PGM point
        // `app#57` keeps (214.5, 13.8) after the library `DCM_re_evaluate`, which solves it to (135.50, 7.25).
        let geometry = self.geometry(g);
        if geometry.is_not_geometry() || !geometry.internal || geometry.pgm.frustum {
            return;
        }
        // The internal set of a spline (`process_spline_and_set_stack`, 0x9a1ad0) has a plain `DCM2_geometry`, whose
        // slot 42 is the base `update_system_geometry` (0x5b0460) with no body.
        if self.is_app_set(g) {
            return;
        }
        self.update_system_geometry(g);
    }

    /// The base `DCM2_g_node::update_internal_geometry()` (slot 204, 0x5edfd0) of a split child of `make_split_child`
    /// (0x9c06d0) with the parent `parent`. The geometry of the child is a `DCM2_copy_geometry` of the geometry of the
    /// parent. O(1).
    ///
    /// 1. Slot 113 (`angle_only`, `DCM2_split_child_data::angle_only`, 0x9aeed0): with a position-only partner of the
    ///    parent (slot 59), `DCM2_geometry::update_transforms` (0x5bc0b0). That function copies the five transform
    ///    slots of the original (slot 177) into the copy, as step 2 does. The copy is the same after a second call.
    /// 2. The copy has no frustum bits (+32 = 0), thus slot 48 (`parent`) follows (0x5ee038). A parent with the fixed
    ///    state 0 (+140) gives `update_transforms` (0x5ee0bf): the five transform slots of the copy get the slots of
    ///    its original (slot 177, the copy +392). That is the geometry of the parent, or the root geometry of the
    ///    parents for a child of a child ([`Geometry::copy_of`]).
    ///
    /// [`Geometry::copy_of`]: super::nodes::Geometry::copy_of
    /// 3. Slot 42 of the copy (`update_system_geometry`, 0x5b0460) has no body.
    ///
    /// Measured with `gdb` in `gen_471_30` (a watchpoint on the slot 0 of the copy geometries cn 25 and cn 26): the
    /// output of the first `DCM_re_evaluate` writes the identity of the fixed parent into the slot 0 of the two
    /// children through the call at 0x5ee0bf. A child of a free parent (cn 30) keeps its slots. Thus the next
    /// `DCM_re_evaluate` aligns the children from the position of the parent.
    fn split_child_update_internal_geometry(&mut self, g: Id<GNode>, parent: Id<GNode>) {
        let original = self
            .geometry(g)
            .original
            .expect("the geometry of a split child is a DCM2_copy_geometry (make_split_child, 0x9c06d0)");
        if self.angle_only(g) || self.g_nodes[parent].fixed == FixedState::FIXED {
            let slots = self.geometries[original].slots.slots;
            self.geometry_mut(g).slots.slots = slots;
        }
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

    /// A split child of `make_split_child` (0x9c06d0) of the point: a copy of its geometry, with the parent link.
    fn split_child(s: &mut System<TestApp>, parent: Id<GNode>) -> Id<GNode> {
        let id = s.g_nodes[parent].geometry;
        let copy = crate::system::nodes::Geometry::copy_of(&s.geometries[id], id);
        let bonds = s.bond_lists.insert(crate::model::list::NodeList::new());
        let child = s.insert_g_node(copy, bonds);
        s.split_nodes.parent.insert(child, parent);
        s.split_nodes.children.insert(parent, vec![child]);
        child
    }

    #[test]
    fn a_split_child_of_a_fixed_parent_gets_the_slots_of_the_parent() {
        let (mut s, [point, _]) = system();
        let child = split_child(&mut s, point);
        moved(&mut s, child);
        let parent_slots = s.geometry(point).slots.slots;
        // A free parent: the child keeps its slots, and slot 42 of the copy writes no cache.
        s.g_nodes[point].fixed = FixedState::FREE;
        let moved_slots = s.geometry(child).slots.slots;
        s.update_internal_geometry(child);
        assert_eq!(s.geometry(child).slots.slots, moved_slots);
        assert_eq!(s.geometry(child).cached, None);
        // A fixed parent: `update_transforms` (0x5bc0b0) copies the five slots of the parent.
        s.g_nodes[point].fixed = FixedState::FIXED;
        s.update_internal_geometry(child);
        assert_eq!(s.geometry(child).slots.slots, parent_slots);
        assert_eq!(s.geometry(child).cached, None);
    }

    #[test]
    fn an_application_point_keeps_its_cache() {
        let (mut s, [point, _]) = system();
        let before = s.geometry(point).cached;
        moved(&mut s, point);
        s.update_internal_geometry(point);
        assert_eq!(s.geometry(point).cached, before);
    }

    /// A point of the PGM frustum (the bit 0 of +32 clear, the bits 1 and 2 set, as `switch_to_pgm_frustum` and
    /// `set_pgm_managed` give): 0x5edfd0 goes to its end at the test of the bit 1, thus the cache keeps the value of
    /// the profile manager. The pgm seed 2195: `app#57` keeps (214.5, 13.8) in the original.
    #[test]
    fn a_point_of_the_pgm_frustum_keeps_its_cache() {
        let (mut s, [point, _]) = system();
        let geometry = s.geometry_mut(point);
        geometry.internal = true;
        geometry.pgm = crate::pgm::frustum::PgmBits::added(AppPtr::from_addr(57));
        geometry.cached = Some(GeometryValue::Point {
            position: Vec2::new(214.5, 13.8),
        });
        moved(&mut s, point);
        s.update_internal_geometry(point);
        assert_eq!(
            s.geometry(point).cached,
            Some(GeometryValue::Point {
                position: Vec2::new(214.5, 13.8)
            })
        );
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
