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

use super::System;
use super::nodes::{DNode, GNode};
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
    ///    the help object of the end with the g node `g` (the first such end) gives slot 3 (`vector(true)`). A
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
    /// # Panics
    ///
    /// For an end with a help parameter (task T.4).
    pub(crate) fn dimension_vector(&self, d: Id<DNode>, g: Id<GNode>, ends: [Id<GNode>; 2]) -> Option<Vec2> {
        let kind = self.geometry(g).kind;
        let in_mask = u32::try_from(kind.0)
            .ok()
            .filter(|&t| t <= 21)
            .is_some_and(|t| HELP_POINT_TYPES >> t & 1 != 0);
        if !in_mask {
            return None;
        }
        // `enquire_help_point(g)` (slot 16, 0x382d00): `matches_fp` finds the first end with the geometry of `g`.
        let end = ends.iter().position(|&e| e == g)?;
        let data = &self.d_nodes[d].data;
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
            let (point, _) = gm_projected_point(v, &self.bond_geometry(g), &globals.view);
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
