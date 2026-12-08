//! The help point enquiry of a dimension: `DCM_help_point(ds, g, d, point)` (0x39aaf0).
//!
//! The path of the original: `dimension_system::help_point` (0x3a5160) calls `DCM2_idim_sys_manager::help_point`
//! (0x692b00), which calls `DCM2_idimension_system::help_point` (0x632390) on the partition of `g` (slot 224 of `g`).
//! That function calls slot 196 of the d node, `DCM2_d_node::enquire_help_point(g, point, refresh)` (0x3fee60), with
//! `refresh` true if the state of the g2 globals of the partition (global data +256, its dword +0) is 0.
//!
//! The function writes the point only on some paths (refer to `System::enquire_help_point`). Thus the result is
//! `None` for a point that the original does not write.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode, Geometry};
use crate::measure::dimension_points::{gm_near_point, gm_projected_point};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;

/// The geometry types that have a help point in the dimension data: the mask 0x3C107C of
/// `DCM2_dimension_data::dimension_vector` (0x384700) and `enquire_help_point(g)` (slot 16, 0x382d00).
const HELP_POINT_TYPES: u32 = 0x003C_107C;

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::help_point(g, d, point)` (0x692b00): the help point of the d node `d` on the g node `g`.
    /// O(1) plus the geometry reads of `Self::enquire_help_point`.
    ///
    /// The g2 globals of the partition of `g` become active (refer to [`Self::use_g2`]). The help point enquiry then
    /// refreshes the two geometries of `d` if the apply state of the partition is 0.
    ///
    /// # Panics
    ///
    /// For the panics of `Self::enquire_help_point`.
    pub fn help_point(&mut self, g: Id<GNode>, d: Id<DNode>) -> Option<Vec2> {
        let p = self.partition_of(g);
        self.use_g2(p);
        let refresh = self.globals.apply_state.0 == 0;
        self.enquire_help_point(d, g, refresh)
    }

    /// `DCM2_d_node::enquire_help_point(g, point, refresh)` (slot 196, 0x3fee60). O(1) plus the geometry reads.
    ///
    /// 1. `DCM2_switch_to` (0x5a6b80) on the g2 globals of the geometry of the first end. In the port, the manager
    ///    globals byte +254 is set and the byte +32 is clear (refer to `System::variable_value`), thus the switch
    ///    gives 0 and `DCM2_apply_transforms` does not change the state.
    /// 2. With `refresh`: slot 46 (`update_cache_on_required(1)`, 0x5e3f70) of the g node of each end, in the
    ///    sequence of the ends. That slot calls slot 45 (`update_cache(true, true, true, 1)`) of the base of the
    ///    original (slot 62, then slot 308 `offset_and_copy_base`, 0x5e3f10). The port has no offset node and no copy
    ///    node, thus the base is the original of a split child ([`Self::split_original`]). The recompute flag of
    ///    step 4 is then 1.
    /// 3. `DCM2_dimension_data::dimension_vector(geometry of g, point)` (0x384700): for a type of the mask 0x3C107C,
    ///    the help object of the first end with the geometry of `g` (`matches_fp`) gives slot 3 (`vector(true)`). A
    ///    single-geometry dimension data gives no vector.
    /// 4. Else a point gives its position (slot 50, `point_value(true)`). Each other type calls slot 153 of the d node
    ///    ([`Self::calculate_enquired_help_point`]).
    ///
    /// # Panics
    ///
    /// For a help point of the end that is a help parameter (a curve): slot 3 of `DCM2_help_parameter` in
    /// `dimension_vector` comes with task T.4. For the panics of [`Self::calculate_enquired_help_point`].
    pub(crate) fn enquire_help_point(&mut self, d: Id<DNode>, g: Id<GNode>, refresh: bool) -> Option<Vec2> {
        let ends = self.d_nodes[d].bonds.map(|bond| self.bonds[bond].g_node);
        self.use_g2(self.partition_of(ends[0]));
        if refresh {
            for end in ends {
                let base = self.split_original(end);
                self.update_g_cache(base, true, 1);
            }
        }
        if let Some(v) = self.dimension_vector(d, g, ends) {
            return Some(v);
        }
        if self.geometry(g).kind == GeometryKind::POINT {
            let globals = self.bond_globals();
            return Some(self.bond_geometry(g).value(&globals.view));
        }
        self.calculate_enquired_help_point(d, g, ends)
    }

    /// `DCM2_dimension_data::dimension_vector(geometry, &v)` (0x384700) of the data of `d` for the geometry of the g
    /// node `g`. `ends` are the g nodes of the two ends. `None` if the data has no help point for the geometry. O(1).
    ///
    /// `enquire_help_point(geometry)` (slot 16, 0x382d00) selects the end: the geometry of each end of the data is the
    /// geometry of the g node of the bond, and [`Self::matches_fp`] compares it with the geometry of `g`, end 0 first.
    /// Thus `g` can be the original g node of a split child at an end: the two geometries have one application
    /// pointer. Measured with `gdb` in `cad_27886_30` (CAD profile): `DCM_help_point` of the circle 10 and the
    /// distance 19 gets the original g node of the circle, and end 1 of the d node is its split child (a
    /// `DCM2_copy_geometry` with the same application pointer). The help vector of end 1 gives the point, and
    /// slot 153 does not run.
    ///
    /// # Panics
    ///
    /// For an end with a help parameter (task T.4).
    pub(crate) fn dimension_vector(&self, d: Id<DNode>, g: Id<GNode>, ends: [Id<GNode>; 2]) -> Option<Vec2> {
        self.data_dimension_vector(&self.d_nodes[d].data, g, ends)
    }

    /// [`Self::dimension_vector`] of the dimension data `data`, whose ends have the geometries of the g nodes `ends`.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For an end with a help parameter (task T.4).
    pub(crate) fn data_dimension_vector(
        &self,
        data: &crate::model::dimension::DimensionData,
        g: Id<GNode>,
        ends: [Id<GNode>; 2],
    ) -> Option<Vec2> {
        let kind = self.geometry(g).kind;
        let in_mask = u32::try_from(kind.0)
            .ok()
            .filter(|&t| t <= 21)
            .is_some_and(|t| HELP_POINT_TYPES >> t & 1 != 0);
        if !in_mask {
            return None;
        }
        let geometry = self.g_nodes[g].geometry;
        let end = ends
            .iter()
            .position(|&e| self.matches_fp(self.g_nodes[e].geometry, geometry))?;
        if !data.help_points[end] {
            return None;
        }
        if let Some(vector) = &data.vectors[end] {
            return Some(vector.vector(self.globals.apply_state, true));
        }
        assert!(
            data.parameters[end].is_none(),
            "slot 3 of a help parameter in DCM2_dimension_data::dimension_vector (0x384700) for DCM_help_point comes \
             with task T.4"
        );
        None
    }

    /// `matches_fp(a, b)` (0x380470): `true` if the geometries `a` and `b` are one geometry for the application. O(1).
    ///
    /// The original first compares the types of slot 115 (`offset_base`) of the two geometries, and `a == b` gives
    /// `true`. Then:
    ///
    /// 1. If `a` has an application pointer (+40), the result is the compare of that pointer with the pointer of `b`.
    ///    If the two are different, the original compares the pointer of `offset_base(a)` again.
    /// 2. Else, if `b` has an application pointer, the result is the compare of the pgm frustum pointers (+48) of `a`
    ///    and `b`, then of `offset_base(a)` and `b`.
    /// 3. Else the result is the compare of slot 177 (`original`) of `a` and `b`, then of `offset_base(a)` and `b`.
    ///
    /// In the port, `offset_base` (0x5da4c0, and 0x5d6d50 of a `DCM2_copy_geometry`) gives the geometry itself: a copy
    /// has an offset base (+400) or an original offset curve (the type bits 0xF0000) only for an offset curve, which
    /// the port does not have. Thus each second compare is the same as the first. The port has no PGM geometry, thus
    /// each pgm frustum pointer is null, and step 2 gives `true`.
    pub(crate) fn matches_fp(&self, a: Id<Geometry>, b: Id<Geometry>) -> bool {
        let (ga, gb) = (&self.geometries[a], &self.geometries[b]);
        if ga.kind != gb.kind {
            return false;
        }
        if a == b {
            return true;
        }
        if ga.app != AppPtr::NULL {
            return ga.app == gb.app;
        }
        if gb.app != AppPtr::NULL {
            return true;
        }
        ga.original.unwrap_or(a) == gb.original.unwrap_or(b)
    }

    /// `DCM2_d_node::calculate_enquired_help_point(g, point, recompute)` (slot 153, 0x404da0) for a geometry that is
    /// not a point and has no help point. `ends` are the g nodes of the two ends. O(1).
    ///
    /// `g` must be the g node of an end, else the function writes nothing. The other end is the geometry o. For a type
    /// of `d` other than 0 and 38, and for a type 0 or 38 with no directed distance (`directed_distance` gives 0):
    ///
    /// 1. If o is an alias of a parametric (`an_alias_parametric`: the alias 3) and the data has a help point for o,
    ///    the point is the projection of that help point onto the geometry of `g` (`DCM2_gm_projected_point`, with no
    ///    flag).
    /// 2. Else `DCM2_gm_near_point(&q, geometry of end 1, geometry of end 0, &failed)` (0x5ccef0), with `failed` true
    ///    at the start. If `failed` is false, the point is the near point on end 0 for `g` at end 0, else q.
    ///
    /// # Panics
    ///
    /// For a directed distance (the type 0 or 38 with a directed record, or with bit 2 of the flag word +120): the
    /// directed paths of the function come with task T.4. For the panics of `DCM2_gm_near_point` and of
    /// [`Self::dimension_vector`].
    fn calculate_enquired_help_point(&self, d: Id<DNode>, g: Id<GNode>, ends: [Id<GNode>; 2]) -> Option<Vec2> {
        let other = if g == ends[0] {
            ends[1]
        } else if g == ends[1] {
            ends[0]
        } else {
            return None;
        };
        let data = &self.d_nodes[d].data;
        if matches!(data.kind.0, 0 | 38) {
            // Slot 166 (`prune_angle_component`, 0x3fe240) gives 0 for a `DCM2_d_node`.
            assert!(
                data.directed.is_none() && data.flags & 4 == 0,
                "the directed distance paths of DCM2_d_node::calculate_enquired_help_point (0x404da0) come with task \
                 T.4"
            );
        }
        let globals = self.bond_globals();
        let kind = self.geometry(other).kind;
        // `DCM2_g_node::an_alias_parametric` (0x591380): no bit of the mask 0xA703800, and the alias 3 (slot 3).
        if kind.type_bit() & 0x0A70_3800 == 0
            && kind.class_alias() == GeometryKind::ELLIPSE
            && let Some(v) = self.dimension_vector(d, other, ends)
        {
            let (point, _) = gm_projected_point(v, &self.bond_geometry(g), &globals);
            return Some(point);
        }
        let (on_first, q, failed) = gm_near_point(
            &self.bond_geometry(ends[1]),
            &self.bond_geometry(ends[0]),
            &globals.view,
            globals.linear,
        );
        if failed {
            None
        } else if g == ends[0] {
            Some(on_first)
        } else {
            Some(q)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::NodeList;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// Put a new g node with the geometry `geometry` into `s`, and give its id and the id of its geometry.
    fn insert(s: &mut System<TestApp>, geometry: Geometry) -> (Id<GNode>, Id<Geometry>) {
        let bonds = s.bond_lists.insert(NodeList::new());
        let g = s.insert_g_node(geometry, bonds);
        (g, s.g_nodes[g].geometry)
    }

    #[test]
    fn matches_fp_compares_the_application_pointers_then_the_originals() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let circle = |app: usize| Geometry::new(GeometryKind::CIRCLE, AppPtr::from_addr(app), true);
        let (_, c7) = insert(&mut s, circle(7));
        let (_, c8) = insert(&mut s, circle(8));
        let (_, p7) = insert(&mut s, Geometry::new(GeometryKind::POINT, AppPtr::from_addr(7), true));
        let copy = Geometry::copy_of(&s.geometries[c7], c7);
        let (_, child) = insert(&mut s, copy);
        assert!(s.matches_fp(c7, c7));
        // A split child has the application pointer of its parent.
        assert!(s.matches_fp(child, c7) && s.matches_fp(c7, child));
        assert!(!s.matches_fp(c7, c8));
        // The types must be the same.
        assert!(!s.matches_fp(p7, c7));
        // With no application pointer at `a`, an application geometry `b` matches: the pgm frustum pointers are null.
        let (_, none_1) = insert(&mut s, circle(0));
        assert!(s.matches_fp(none_1, c8));
        assert!(!s.matches_fp(c8, none_1));
        // With no application pointer at the two geometries, slot 177 (the original) decides.
        let (_, none_2) = insert(&mut s, circle(0));
        assert!(!s.matches_fp(none_1, none_2));
        let copy = Geometry::copy_of(&s.geometries[none_1], none_1);
        let (_, none_copy) = insert(&mut s, copy);
        assert!(s.matches_fp(none_copy, none_1) && s.matches_fp(none_1, none_copy));
    }

    /// `cad_27886_30` (CAD profile): the end 1 of the DISTANCE between a point and a circle is a split child of the
    /// circle. `DCM_help_point` of the circle gives the help vector of end 1, and does not ask slot 153.
    #[test]
    fn the_help_point_of_the_original_of_a_split_child_is_the_help_vector_of_the_child() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([2.4, 0.5]));
        app.shapes.insert(2, Shape::Circle([1.2, 1.8], 0.25));
        app.dimensions.insert(10, (DType::Distance, 0.5));
        app.dimension_points.borrow_mut().insert((10, 2), [0.5, -0.5]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let d = s.add_d(AppPtr::from_addr(10), p, c).expect("a distance");
        let vector = s.d_nodes[d].data.vectors[1].expect("a help vector on the circle");
        let expected = vector.vector(s.globals.apply_state, true);
        let id = s.g_nodes[c].geometry;
        let copy = Geometry::copy_of(&s.geometries[id], id);
        let (child, _) = insert(&mut s, copy);
        s.g_nodes[child].original = Some(c);
        let h2 = s.d_nodes[d].bonds[1];
        s.bonds[h2].g_node = child;
        assert_eq!(s.help_point(c, d), Some(expected));
    }
}
