//! The spline steps of the reset before a compute (`DCM2_idimension_system::reset_for_compute`, 0x638420) and of the
//! jiggled compute from the solved position (`DCM2_idimension_system::compute_jiggled_from_solved`, 0x64b630), task B.3
//! (part w).
//!
//! `gdb` measured these steps in the generated CAD models of the seeds 11172, 7826, 6281, 868, 1556, 7187, 1186, and
//! 1577, and in `x2_comsol_spline` and `b3_comsol_spline`:
//!
//! - `DCM2_spline_g_node_data::update_rigid` (0x9958e0) of each spline before the reset: no shape changer (+392 is
//!   null) and no set, thus the function changes nothing.
//! - `reset_splines_and_conics_in_list(list, true)` (0x62e690) after the reset of the geometries:
//!   `internal_refresh(true)` (0x98f410) of each regenerated spline. A spline with the dependence CP writes the value of
//!   each control point into the curve. A spline with the dependence `INTERP` and option 17703 = 1 (each CAD model)
//!   gets `set_from_previous`, then `apply_shape_change(false, 0, true, false)`. With option 17703 = 0
//!   (`x2_comsol_spline`), it gets no step.
//! - `compute_jiggled_from_solved` in the state 4: `store_computed` of each spline in the state 0, the jiggled compute
//!   in the state 12, `set_from_computed` in the state 4, `regenerate_parametric_to_normal_compute_recursively`
//!   (0x64b190) of each regenerated spline (no call goes deeper than one level), and `store_computed` again in the state
//!   4.
//!
//! No measured call took the paths of a set, of a conic, or of a split spline. Each of these paths stops by name.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use crate::model::spline::BsCurve;

/// The type bits of a set geometry (0x4000380): the walks of the three lists go into the member list (slot 26) of such
/// a node.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The type bits of a dependee that `regenerate_parametric_to_normal_compute_recursively` (0x64b190) transforms.
const DEPENDEE_TYPE_BITS: u32 = 0x000F_047F;

/// The key of option 17703 (`FDCM_OPKEY_STATUSES_MODE`).
const STATUSES_MODE: i32 = 17703;

/// The `DCM_bs_dependence` `INTERP` (node data +40).
const INTERP: i32 = 1;

/// Stop at a part of the spline reset that no scenario reaches.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) in the spline reset comes with task B.3 (part w)")
}

impl<F: Application> System<F> {
    /// `true` if the global data of the partition `p` counts a spline (+28) or a conic (+32): the test of the qword
    /// +28 in `reset_for_compute` (0x638420), `do_the_compute` (0x64aff0), and `compute_jiggled_from_solved`
    /// (0x64b630). O(1).
    pub(crate) fn splines_or_conics(&self, p: Id<Partition>) -> bool {
        let data = &self.partitions[p].global_data;
        data.splines != 0 || data.conics != 0
    }

    /// The first step of `reset_for_compute` (0x638420): with a spline or a conic in the global data,
    /// `DCM2_g_node_list::update_rigid_splines_and_conics` (0x72cd20) on the unknown list (+56), the resolved list
    /// (+72), and the unresolved list (+80). Each spline that is its own original (slot 62) gets
    /// [`Self::spline_update_rigid`]. O(n) in the g nodes.
    ///
    /// A set node walks its member list (slot 26) with the same function.
    ///
    /// # Panics
    ///
    /// For a conic that is its own original (`DCM2_conic_g_node_data::update_rigid`, 0x30ee30), and for a relative
    /// transform node (the port keeps no member list for it).
    pub(crate) fn update_rigid_splines_and_conics(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
            self.update_rigid_splines_and_conics_of(&nodes);
        }
    }

    /// The walk of `DCM2_g_node_list::update_rigid_splines_and_conics` (0x72cd20) on the nodes `nodes` of a list, from
    /// the head. O(n) in the nodes and the members.
    fn update_rigid_splines_and_conics_of(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let geometry = self.geometry(g);
            let original = self.split_original(g) == g;
            match geometry.kind {
                GeometryKind::SPLINE if original => self.spline_update_rigid(g),
                GeometryKind::CONIC if original => self.conic_update_rigid(g),
                _ if self.is_app_set(g) => {
                    let members = self.set_members(g);
                    self.update_rigid_splines_and_conics_of(&members);
                }
                _ => assert!(
                    geometry.type_bit & SET_TYPE_BITS == 0,
                    "update_rigid_splines_and_conics (0x72cd20) of the members of a relative transform node comes \
                     with task B.5"
                ),
            }
        }
    }

    /// `DCM2_spline_g_node_data::update_rigid()` (0x9958e0) of the spline `g`. O(n) in the control points.
    ///
    /// The function returns with no change for a spline with a shape changer (+392, null in the port), a system node
    /// (slot 55, `system(false)`), and the dependence `INTERP`. Else only a spline in a set of the type 10 (`my_set`)
    /// acts, with the manager globals byte +33 clear (0 in the port). For each control point i with a g node: c is the
    /// control point i of the curve (slot 142, `spline_control_point(i, false, false)`: (x / w, y / w) if w > 0.0, else
    /// (0, 0)), and v the position of the g node (slot 50, `point_value(false)`). If |v − c| is more than the linear
    /// resolution, the control point i of the curve becomes v (slot 145).
    fn spline_update_rigid(&mut self, g: Id<GNode>) {
        if self.system_node(g) || self.spline(g).dependence == INTERP {
            return;
        }
        let Some(set) = self.my_set(g) else {
            return;
        };
        if self.geometry(set).kind.0 != 10 {
            return;
        }
        let linear = self.globals.resolutions.linear;
        for i in 0..self.spline(g).control_nodes.len() {
            let Some(cp) = self.control_point(g, i) else {
                continue;
            };
            let [px, py, w] = self.spline(g).curve.points[i];
            let c = if w > 0.0 {
                d3u::geom::Vec2::new(px / w, py / w)
            } else {
                d3u::geom::Vec2::ZERO
            };
            let [x, y] = self.control_point_position(cp);
            let v = d3u::geom::Vec2::new(x, y);
            if (v - c).length() > linear {
                self.spline_update_control_point(g, i, [x, y]);
            }
        }
    }

    /// `DCM2_idimension_system::reset_all_splines_and_conics()` (0x636100), also inline in `reset_for_compute`
    /// (0x638420) after the reset of the geometries: with a spline or a conic in the global data,
    /// `reset_splines_and_conics_in_list(list, true)` (0x62e690) on the unknown list (+56), the resolved list (+72), and
    /// the unresolved list (+80). O(n) in the g nodes, plus the refresh of each regenerated spline.
    ///
    /// Each spline that `a_regenerated_parametric(false)` accepts gets [`Self::spline_internal_refresh`].
    ///
    /// # Panics
    ///
    /// For a set node: the walk of its member list with `false`, `update_scale_direction_from_set` (0x9978d0), and slot
    /// 231 of the set come with task B.5. Also for a conic (`a_regenerated_parametric` stops), and for the stops of
    /// [`Self::spline_internal_refresh`].
    pub(crate) fn reset_all_splines_and_conics(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            self.reset_splines_and_conics_in_list(list);
        }
    }

    /// `reset_splines_and_conics_in_list(list, true)` (0x62e690) of `list`, from the head. O(n) in the nodes, plus the
    /// refresh of each regenerated spline.
    ///
    /// # Panics
    ///
    /// As [`Self::reset_all_splines_and_conics`].
    ///
    /// A set walks its member list with `a2` false (the values of the control points with no transform). Slots 230 and
    /// 231 of a rigid set are the base getters (null), thus `update_scale_direction_from_set` does not run.
    fn reset_splines_and_conics_in_list(&mut self, list: Id<NodeList<GNode>>) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
        self.reset_splines_and_conics_of(&nodes, true);
    }

    /// The walk of `reset_splines_and_conics_in_list(list, a2)` (0x62e690) on the nodes `nodes` of a list. O(n).
    ///
    /// # Panics
    ///
    /// For a conic with `a2` false, for the members of a uni-scalable set, and for a relative transform node: task
    /// C.1gm.
    fn reset_splines_and_conics_of(&mut self, nodes: &[Id<GNode>], a2: bool) {
        for &g in nodes {
            let geometry = self.geometry(g);
            let (kind, type_bit) = (geometry.kind, geometry.type_bit);
            if kind == GeometryKind::SPLINE && self.a_regenerated_parametric(g, false) {
                self.spline_internal_refresh_with(g, a2);
                continue;
            }
            if kind == GeometryKind::CONIC && self.a_regenerated_parametric(g, false) {
                // `DCM2_conic_g_node_data::internal_refresh(a2)` (0x30c3b0).
                assert!(
                    a2,
                    "DCM2_conic_g_node_data::internal_refresh(false) of a conic in a set comes with task C.1gm"
                );
                self.conic_internal_refresh(g);
                continue;
            }
            if self.is_app_set(g) {
                let members = self.set_members(g);
                self.reset_splines_and_conics_of(&members, false);
                // `DCM2_uni_scalable_set_g_node::update_scale_direction_from_set` (0x73a350) acts only on the first
                // member, from the head, that is free (+140 is not 0) and a regenerated parametric.
                assert!(
                    self.app_set_data(g).kind != super::set_node::SetKind::UniScalable
                        || !members.iter().any(|&m| {
                            self.g_nodes[m].fixed != crate::system::nodes::FixedState::FIXED
                                && self.a_regenerated_parametric(m, false)
                        }),
                    "update_scale_direction_from_set (0x73a350) of a uni-scalable set with a free regenerated \
                     parametric member comes with task C.1gm"
                );
                continue;
            }
            assert!(
                type_bit & SET_TYPE_BITS == 0,
                "reset_splines_and_conics_in_list (0x62e690) of the members of a relative transform node comes with \
                 task B.5"
            );
        }
    }

    /// `DCM2_spline_g_node_data::internal_refresh(true)` (0x98f410) of the spline `g`. O(n) in the control points,
    /// plus the solve of an `INTERP` spline.
    ///
    /// 1. The dependence `INTERP` (slot 52 is the base function, +40 is 1): with the byte "use best code" (manager
    ///    globals +19) or option 17703, `DCM2_spline::set_from_previous` (0x5dd310) on the spline of the original (slot
    ///    62): `DCM2_spl_2d::operator=` copies the curve "previous" (+2816) into the curve (+520), with no
    ///    `update_dcm_spline_geometry`. Then slot 21 of the node data, [`Self::apply_shape_change`]`(false, 0, true,
    ///    false)`, with no test of the result. Else the function returns with no step.
    /// 2. Each other dependence: each control point (slot 33) that is not null writes its value (slot 169,
    ///    `value(true)`) into the curve with `spline_update_control_point` (slot 145). A spline in a scalable set reads
    ///    the child of each control point in the set (`find_child_in_given_set`): the port has no set.
    ///
    /// The two callers of the port (`process_spline` and [`Self::reset_all_splines_and_conics`]) give the argument
    /// `true`. The original gives `false` only in the walk of the member list of a set: refer to
    /// [`Self::spline_internal_refresh_with`].
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::apply_shape_change`].
    pub(crate) fn spline_internal_refresh(&mut self, g: Id<GNode>) {
        self.spline_internal_refresh_with(g, true);
    }

    /// `DCM2_spline_g_node_data::internal_refresh(a1)` (0x98f410) of the spline `g`: refer to
    /// [`Self::spline_internal_refresh`]. With `a1` false, step 2 reads the values of the control points with no
    /// transform (slot 169, `value(false)`, the cached position). O(n) in the control points.
    ///
    /// # Panics
    ///
    /// For a spline in a scalable set (`find_child_in_given_set`): task C.1gm. Also for the stops of
    /// [`Self::apply_shape_change`].
    pub(crate) fn spline_internal_refresh_with(&mut self, g: Id<GNode>, a1: bool) {
        if self.spline(g).dependence == INTERP {
            if self.globals.use_best_code || self.globals.options.flag(STATUSES_MODE) {
                let original = self.split_original(g);
                let spline = self.spline_mut(original);
                spline.curve = spline.previous.clone();
                self.copy_curve_to_split_family(original);
                let _ = self.apply_shape_change(g, false, 0, true, false);
            }
            return;
        }
        assert!(
            self.my_set(g)
                .is_none_or(|s| self.app_set_data(s).kind == super::set_node::SetKind::Rigid),
            "find_child_in_given_set of a spline in a scalable set in internal_refresh (0x98f410) comes with task C.1gm"
        );
        let view = self.bond_globals().view;
        for i in 0..self.spline(g).control_nodes.len() {
            if let Some(cp) = self.control_point(g, i) {
                let [x, y] = if a1 {
                    let v = self.bond_geometry(cp).value(&view);
                    [v.x, v.y]
                } else {
                    self.control_point_position(cp)
                };
                self.spline_update_control_point(g, i, [x, y]);
            }
        }
    }

    /// The spline steps of `DCM2_spline_g_node_data::invert_transform` (slot 19 of the node data, 0x98e5d0), or with
    /// `last_step` of `invert_transform_last_step` (slot 20, 0x988e40), after the base function of `DCM2_g_node_data`.
    /// The undo of the partition calls them for each spline of its lists. O(n) in the control points and the
    /// conditions, plus the bonds of `a_regenerated_parametric`.
    ///
    /// 1. `invert_transform`: `in_configuring_workflow` (0x63cb30) is false for the base manager (manager slots 21 and
    ///    22 are the base functions), thus the shape changer is not read. If `a_regenerated_parametric(g, false)`
    ///    ([`Self::a_regenerated_parametric`]) is true, `DCM2_spline::undo` (0x5ddf80) on the spline of the original
    ///    (slot 62) exchanges the curve (+520) and the curve "previous" (+2816), and `update_dcm_spline_geometry(false)`
    ///    (0x5db6f0) writes the limits (`SplineGeometry::update_limits`). Then
    ///    `undo_interp_data_to_previous` (0x98e520) gives `DCM2_ic_node::restore_data_to_previous` (0x622880) to each
    ///    condition of `g`, from the head ([`super::spline_interp::InterpCondition::restore_data_to_previous`]).
    /// 2. `invert_transform_last_step`: if `a_regenerated_parametric(g, false)` is true, `DCM2_spline::undo_last_step`
    ///    (0x5ddfb0) on the spline of the original exchanges the curve and the curve "inter" (+2104), and
    ///    `update_dcm_spline_geometry(false)` writes the limits. The conditions do not change.
    ///
    /// `gdb` measured the CAD model of the seed 1948: in `DCM_undo_evaluation(0)`, `invert_transform` calls
    /// `DCM2_spline::undo`, and the curve of the next drag is the curve "previous" of the last drag. The discontinuities,
    /// the cache of slot 175, and the length cache of `update_dcm_spline_geometry` are not in the port.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::a_regenerated_parametric`].
    pub fn spline_invert_transform(&mut self, g: Id<GNode>, last_step: bool) {
        if self.a_regenerated_parametric(g, false) {
            let original = self.split_original(g);
            let spline = self.spline_mut(original);
            if last_step {
                std::mem::swap(&mut spline.curve, &mut spline.inter);
            } else {
                std::mem::swap(&mut spline.curve, &mut spline.previous);
            }
            spline.update_limits();
            self.copy_curve_to_split_family(original);
        }
        if !last_step {
            for c in &mut self.spline_mut(g).conditions {
                c.restore_data_to_previous();
            }
        }
    }

    /// The splines and the conics of the three lists of `p` (the unknown list +56, the resolved list +72, and the
    /// unresolved list +80), each from the head, that are their own original (slot 62). O(n) in the nodes.
    ///
    /// # Panics
    ///
    /// For a set (refer to `incremental_spline`).
    fn original_splines(&self, p: Id<Partition>, step: &str) -> Vec<Id<GNode>> {
        let q = &self.partitions[p];
        let mut splines = Vec::new();
        for list in [q.unknown, q.resolved, q.unresolved] {
            splines.extend(self.incremental_splines_of(list, step));
        }
        splines
    }

    /// `DCM2_idimension_system::splines_and_conics_inter_eq_current(false)` (0x63c6a0) of `prepare_drag` (0x436530,
    /// the `e_status` 1 and 3): with a spline or a conic in the global data, `DCM2_spline::inter_eq_current` (0x5dd300)
    /// of each spline: `DCM2_spl_2d::reload` of the curve "inter" ([`Self::reload_curve`], in the apply state of the
    /// caller). A conic gets `DCM2_conic::inter_eq_current` (0x306b50, [`Self::conic_reload_copy`]). O(n) in the nodes,
    /// plus the control points.
    ///
    /// `gdb` measured the CAD model of the seed 13552: each `DCM_dynamic_evaluateg` after the first reloads "inter"
    /// here, and the `DCM_undo_evaluation(1)` after them takes that curve (`undo_last_step`).
    ///
    /// # Panics
    ///
    /// For the stops of `original_splines` and [`Self::reload_curve`].
    pub(crate) fn drag_splines_inter_eq_current(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        for g in self.original_splines(p, "splines_and_conics_inter_eq_current") {
            if self.geometry(g).kind == GeometryKind::CONIC {
                self.conic_reload_copy(g, super::conic::INTER);
                continue;
            }
            let copy = self.reload_curve(g);
            self.spline_mut(g).inter = copy;
        }
    }

    /// The two spline steps of `prepare_drag` (0x436530) for the `e_status` 2 (a drag after an undo), after
    /// `toggle_status`. O(n) in the nodes, plus the control points.
    ///
    /// 1. `splines_and_conics_swap_previous_inter` (0x63c6f0): with a spline or a conic in the global data (the qword
    ///    +28), `DCM2_spline::swap_previous_inter` exchanges the curves "inter" and "previous".
    /// 2. `splines_and_conics_previous_eq_current(false, true)` (0x63c620): with a spline or a conic, in the apply state
    ///    0 (`DCM2_apply_transforms(globals, false, 0)`), `DCM2_spline::previous_eq_current` reloads "previous" from the
    ///    curve. The state 0 reads the control points with no transform.
    ///
    /// A conic gets `DCM2_conic::swap_previous_inter` (0x3072b0, [`Self::conic_swap_previous_inter`]) and
    /// `DCM2_conic::previous_eq_current` (0x306b40, [`Self::conic_reload_copy`]) in the same walks.
    ///
    /// # Panics
    ///
    /// For the stops of `original_splines` and [`Self::reload_curve`].
    pub(crate) fn drag_splines_after_undo(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        let splines = self.original_splines(p, "splines_and_conics_swap_previous_inter");
        for &g in &splines {
            if self.geometry(g).kind == GeometryKind::CONIC {
                self.conic_swap_previous_inter(g);
                continue;
            }
            let spline = self.spline_mut(g);
            std::mem::swap(&mut spline.inter, &mut spline.previous);
        }
        self.previous_eq_current_of(&splines);
    }

    /// `splines_and_conics_previous_eq_current(false, true)` (0x63c620) of the partition `p`: with a spline or a conic
    /// in the global data, the second step of [`Self::drag_splines_after_undo`]. O(n) in the nodes, plus the control
    /// points.
    ///
    /// # Panics
    ///
    /// For the stops of `original_splines` and [`Self::reload_curve`].
    pub(crate) fn splines_and_conics_previous_eq_current(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        let splines = self.original_splines(p, "splines_and_conics_previous_eq_current");
        self.previous_eq_current_of(&splines);
    }

    /// The walk of `splines_and_conics_previous_eq_current(false, true)` (0x63c620) on the original splines and conics
    /// `splines`: in the apply state 0, each spline reloads "previous" from its curve, and each conic reloads its copy
    /// "previous". O(n) in the control points.
    fn previous_eq_current_of(&mut self, splines: &[Id<GNode>]) {
        let state = std::mem::take(&mut self.globals.apply_state);
        for &g in splines {
            if self.geometry(g).kind == GeometryKind::CONIC {
                self.conic_reload_copy(g, super::conic::PREVIOUS);
                continue;
            }
            let copy = self.reload_curve(g);
            self.spline_mut(g).previous = copy;
        }
        self.globals.apply_state = state;
    }

    /// `DCM2_spl_2d::reload(spline)` (0x985b40) of the spline `g`: `DCM2_spl_2d::init(spline, true)` (0x9856d0) reads
    /// each control point with slot 142 (`spline_control_point(i, false, true)`, 0x5db040), the weights, and the knots,
    /// and `update_bs2_curve` (0x9854e0) makes the curve again. O(n) in the control points.
    ///
    /// Slot 142 gives (w x, w y)/w of the curve (+520), then the transform of the spline in the apply state
    /// (`DCM2_geometry::apply_transform_to`, refer to [`Self::transformed_position`]) in a state other than 0. With
    /// each weight 1, the division and the product of `update_bs2_curve` keep the bits, thus the copy is the curve
    /// with the transformed control points.
    ///
    /// # Panics
    ///
    /// For a control point with a weight other than 1 (the plain control points of a rational spline, task B.3).
    pub(crate) fn reload_curve(&self, g: Id<GNode>) -> BsCurve {
        let curve = &self.spline(g).curve;
        let points = curve
            .points
            .iter()
            .map(|&[wx, wy, w]| {
                assert!(
                    w == 1.0,
                    "DCM2_spl_2d::reload (0x985b40) of a rational spline comes with task B.3"
                );
                let p = self.transformed_position(g, Vec2::new(wx, wy));
                [p.x, p.y, w]
            })
            .collect();
        let mut copy = curve.clone();
        copy.points = points;
        copy
    }

    /// The step of `compute_jiggled_from_solved` (0x64b630) after the jiggled compute: with a spline or a conic in the
    /// global data, `restore_conic_and_spline_positions_list` (0x62e3f0) on the unknown list (+56), the resolved list
    /// (+72), and the unresolved list (+80), in the apply state of the caller. O(n) in the g nodes, plus the control
    /// points of each spline.
    ///
    /// Each spline that is its own original (slot 62) gets `DCM2_spline::set_from_computed` (0x5dd3b0): the "computed"
    /// copy of the apply state (refer to [`super::spline_regenerate::computed_index`]) goes into the curve
    /// (`DCM2_spl_2d::operator=`), then `update_dcm_spline_geometry(false)` (0x5db6f0) writes the limits again
    /// ([`super::spline::SplineGeometry::update_limits`]). The discontinuities, the cache of slot 175, and the length
    /// cache of that function are not in the port.
    ///
    /// # Panics
    ///
    /// For a conic (`DCM2_conic::set_from_computed`, 0x306be0).
    pub(crate) fn restore_conic_and_spline_positions(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        let index = super::spline_regenerate::computed_index(self.globals.apply_state);
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            // `DCM2_g_node_iter` (0x5f9970) walks the members of a set after the set.
            for g in self.g_list_tree(list) {
                match self.geometry(g).kind {
                    GeometryKind::SPLINE if self.split_original(g) == g => {
                        let spline = self.spline_mut(g);
                        spline.curve = spline.computed[index].clone();
                        spline.update_limits();
                    }
                    GeometryKind::CONIC if self.split_original(g) == g => self.conic_set_from_computed(g),
                    _ => {}
                }
            }
        }
    }

    /// The three calls of `regenerate_parametrics_to_normal_compute(list, flag)` (0x64b550) in
    /// `compute_jiggled_from_solved` (0x64b630): the resolved list (+72), the unknown list (+56), and the unresolved
    /// list (+80), with one `DCM2_flag`. The calls have no test of the global data. O(n) in the g nodes, plus the
    /// regenerate of each regenerated parametric.
    ///
    /// Each node of a list, from the head, that `a_regenerated_parametric(false)` accepts and that does not have the
    /// flag gets [`Self::regenerate_parametric_to_normal_compute_recursively`]. A set node (slot 26, its member list)
    /// gives the same walk on its members, and not the test of the set node itself.
    ///
    /// # Panics
    ///
    /// For a relative transform node in a partition with a spline or a conic (the port keeps no member list for it),
    /// and for the stops of [`Self::regenerate_parametric_to_normal_compute_recursively`].
    pub(crate) fn regenerate_parametrics_to_normal_compute(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        let mut flagged = Vec::new();
        for list in [q.resolved, q.unknown, q.unresolved] {
            let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
            self.regenerate_parametrics_to_normal_compute_of(p, &nodes, &mut flagged);
        }
    }

    /// The walk of `regenerate_parametrics_to_normal_compute` (0x64b550) on the nodes `nodes` of a list. O(n).
    fn regenerate_parametrics_to_normal_compute_of(
        &mut self,
        p: Id<Partition>,
        nodes: &[Id<GNode>],
        flagged: &mut Vec<Id<GNode>>,
    ) {
        for &g in nodes {
            if self.is_app_set(g) {
                let members = self.set_members(g);
                self.regenerate_parametrics_to_normal_compute_of(p, &members, flagged);
                continue;
            }
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                assert!(
                    !self.splines_or_conics(p),
                    "regenerate_parametrics_to_normal_compute (0x64b550) of the members of a relative transform node \
                     comes with task B.5"
                );
                continue;
            }
            if self.a_regenerated_parametric(g, false) {
                self.regenerate_parametric_to_normal_compute_recursively(g, flagged);
            }
        }
    }

    /// `regenerate_parametric_to_normal_compute_recursively(g, flag)` (0x64b190). `flagged` holds the nodes with the
    /// flag of the caller. O(m) in the m dependees of `g`, plus [`Self::regenerate_during_compute`].
    ///
    /// A node with the flag gives no step. Else the node gets the flag, and:
    ///
    /// 1. T is a copy of the transform slot S(state) of `g` (`DCM2_g_node::get_transform(T, id)`, 0x591910, with the
    ///    id of the tables `CSWTCH_2262` and `CSWTCH_3798`: the same map as [`crate::model::view::ApplyState::slot`]).
    ///    I is `T.inverse(E)` (manager globals +104).
    /// 2. The dependees of `g` ([`Self::stack_all_defining_dependees`] with a new flag), from the top of the stack.
    ///    Only a dependee with a type bit of 0xF047F takes part in the steps 3, 4, and 7.
    /// 3. A dependee that `a_regenerated_parametric(false)` accepts and that does not have the flag of the caller gets
    ///    this function first.
    /// 4. Each dependee: `transform_geometry(I, false)` (slot 236).
    /// 5. [`Self::regenerate_during_compute`]`(false, false)`, with no test of the result.
    /// 6. `DCM2_geometry::reset_current_transform()` (slot 28 of the geometry, 0x5b2110,
    ///    [`Self::reset_current_transform`]), then `transform_geometry(T, false)` of `g`.
    /// 7. Each dependee: `transform_geometry(T, false)`.
    ///
    /// `gdb` measured the calls of the seed 11172 (the state 4): T is the identity, the INTERP spline has four
    /// dependees (the points of its conditions), each slot 236 is `DCM2_g_node::transform_geometry`, and slot 28 is
    /// `DCM2_geometry::reset_current_transform`.
    ///
    /// # Panics
    ///
    /// For the step 3 (no scenario reaches it), and for the stops of the called functions.
    fn regenerate_parametric_to_normal_compute_recursively(&mut self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) {
        if flagged.contains(&g) {
            return;
        }
        flagged.push(g);
        let k = self.globals.apply_state.slot();
        let t = self.geometry(g).slots.slots[k];
        let inverse = t.inverse(self.globals.resolutions.relative);
        let mut dependees = self.stack_all_defining_dependees(g);
        dependees.reverse();
        dependees.retain(|&d| self.geometry(d).type_bit & DEPENDEE_TYPE_BITS != 0);
        for &d in &dependees {
            if self.a_regenerated_parametric(d, false) && !flagged.contains(&d) {
                not_ported(
                    "regenerate_parametric_to_normal_compute_recursively of a dependee that is a regenerated \
                     parametric",
                    0x64_b4a5,
                );
            }
        }
        for &d in &dependees {
            self.transform_geometry(d, &inverse);
        }
        let _ = self.regenerate_during_compute(g, false, false);
        self.reset_current_transform(g);
        self.transform_geometry(g, &t);
        for &d in &dependees {
            self.transform_geometry(d, &t);
        }
    }

    /// `DCM2_geometry::reset_current_transform()` (0x5b2110) of the geometry of `g`: the slot S(state) becomes the
    /// identity (`set_identity`, which keeps the kind of the scale). The table `CSWTCH_846` and the tests of the states
    /// 3, 7 thru 11 give the same map as [`crate::model::view::ApplyState::slot`]. O(1).
    ///
    /// # Panics
    ///
    /// For the types 8 and 9 (`set_directed_identity`, task B.5).
    pub(crate) fn reset_current_transform(&mut self, g: Id<GNode>) {
        if matches!(self.geometry(g).kind.0, 8 | 9) {
            panic!(
                "the directed identity of a scalable set in DCM2_geometry::reset_current_transform (0x5b2110) comes \
                 with task B.5"
            );
        }
        let k = self.globals.apply_state.slot();
        self.geometry_mut(g).slots.slots[k].set_identity();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::transform::Transform2d;
    use crate::model::view::ApplyState;
    use crate::system::spline_shape::tests::{comsol, translation};

    #[test]
    fn an_interp_spline_with_option_17703_off_gets_no_refresh() {
        // `x2_comsol_spline`: the COMSOL profile writes 0 into option 17703, and the byte "use best code" is 0.
        let (mut s, g, _) = comsol();
        let _ = s.globals.options.set_key(STATUSES_MODE, 0, || false);
        s.spline_mut(g).dependence = INTERP;
        s.spline_mut(g).previous.points[1] = [9.0, 9.0, 1.0];
        let before = s.spline(g).curve.clone();
        s.spline_internal_refresh(g);
        assert_eq!(s.spline(g).curve, before);
    }

    #[test]
    fn the_refresh_of_a_cp_spline_writes_the_transformed_control_points() {
        let (mut s, g, points) = comsol();
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[2]).slots.slots[0] = translation(0.5, 0.0);
        s.spline_internal_refresh(g);
        assert_eq!(s.spline(g).curve.points[2], [3.5, 2.0, 1.0]);
        assert_eq!(s.spline(g).curve.points[1], [1.0, 2.0, 1.0]);
    }

    #[test]
    fn the_reset_needs_a_spline_in_the_global_data() {
        let (mut s, g, points) = comsol();
        let p = s.partition_of(g);
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[2]).slots.slots[0] = translation(0.5, 0.0);
        s.update_rigid_splines_and_conics(p);
        s.reset_all_splines_and_conics(p);
        assert_eq!(s.spline(g).curve.points[2], [3.0, 2.0, 1.0]);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        s.update_rigid_splines_and_conics(p);
        s.reset_all_splines_and_conics(p);
        assert_eq!(s.spline(g).curve.points[2], [3.5, 2.0, 1.0]);
    }

    #[test]
    fn the_restore_copies_the_computed_curve_of_the_state() {
        let (mut s, g, _) = comsol();
        let p = s.partition_of(g);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        s.globals.apply_state = ApplyState(0);
        s.store_conic_and_spline_positions(p);
        let stored = s.spline(g).curve.clone();
        s.spline_mut(g).curve.points[1] = [7.0, 8.0, 1.0];
        s.globals.apply_state = ApplyState(4);
        s.restore_conic_and_spline_positions(p);
        assert_eq!(s.spline(g).curve, stored);
        // The state 12 uses the copy 1, which the add wrote.
        s.spline_mut(g).computed[1].points[1] = [5.0, 6.0, 1.0];
        s.globals.apply_state = ApplyState(12);
        s.restore_conic_and_spline_positions(p);
        assert_eq!(s.spline(g).curve.points[1], [5.0, 6.0, 1.0]);
    }

    #[test]
    #[should_panic(expected = "DCM2_spl_2d::reload (0x985b40) of a rational spline")]
    fn the_reload_of_a_rational_spline_stops() {
        let (mut s, g, _) = comsol();
        s.spline_mut(g).curve.points[0][2] = 2.0;
        let _ = s.reload_curve(g);
    }

    #[test]
    fn the_regenerate_to_normal_writes_the_shape_in_the_frame_of_the_spline() {
        // T is the translation (1, 0) of the spline. The control points get the inverse of T, the regenerate writes
        // them into the curve, the spline gets T again, and the control points get T again.
        let (mut s, g, points) = comsol();
        let p = s.partition_of(g);
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(g).slots.slots[0] = translation(1.0, 0.0);
        s.geometry_mut(points[2]).slots.slots[0] = translation(0.5, 0.0);
        s.regenerate_parametrics_to_normal_compute(p);
        let curve = &s.spline(g).curve.points;
        assert_eq!(curve[0], [-1.0, 0.0, 1.0]);
        assert_eq!(curve[2], [2.5, 2.0, 1.0]);
        assert_eq!(s.geometry(g).slots.slots[0], translation(1.0, 0.0));
        assert_eq!(s.geometry(points[2]).slots.slots[0], translation(0.5, 0.0));
        assert_eq!(s.geometry(points[1]).slots.slots[0], Transform2d::IDENTITY);
    }

    #[test]
    fn the_incremental_prepare_accepts_the_g_coi_conditions_and_stops_for_a_coi_condition() {
        use crate::system::spline_interp::{COI, G_COI, InterpCondition};
        let (mut s, g, _) = comsol();
        let q = &s.partitions[s.partition_of(g)];
        let lists = [q.unknown, q.resolved, q.unresolved];
        s.spline_mut(g).conditions.push(InterpCondition::new(0, G_COI));
        for list in lists {
            s.check_incremental_splines(list);
        }
        s.spline_mut(g).conditions.push(InterpCondition::new(1, COI));
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            for list in lists {
                s.check_incremental_splines(list);
            }
        }));
        let message = stop.expect_err("a COI condition stops");
        let text = message
            .downcast_ref::<&str>()
            .copied()
            .or_else(|| message.downcast_ref::<String>().map(String::as_str))
            .unwrap_or("");
        assert!(text.contains("DCM2_ic_node::update_internal_geometry (0x620dd0) of a COI condition"));
    }

    #[test]
    fn reset_current_transform_sets_the_slot_of_the_state_to_the_identity() {
        let (mut s, g, _) = comsol();
        s.globals.apply_state = ApplyState(12);
        s.geometry_mut(g).slots.slots[2] = translation(1.0, 2.0);
        s.geometry_mut(g).slots.slots[0] = translation(3.0, 4.0);
        s.reset_current_transform(g);
        assert_eq!(s.geometry(g).slots.slots[2], Transform2d::IDENTITY);
        assert_eq!(s.geometry(g).slots.slots[0], translation(3.0, 4.0));
    }
}
