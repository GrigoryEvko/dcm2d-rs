//! The regenerate of the splines at the end of a solve (task B.3, part n): the steps of `tidy_up` (0x6486b0, the
//! decompiled lines 47 thru 65) after `process_statuses(0)`.
//!
//! 1. `DCM2_idimension_system::regenerate_all_splines_and_conics(false, true)` (0x636040) on the unknown list (+56),
//!    the resolved list (+72), and the unresolved list (+80): `DCM2_spline_g_node_data::regenerate_spline_or_conic`
//!    (0x99c990) and `apply_external_shape_change` (0x99be20) of each regenerated spline.
//! 2. `DCM2_g_node_list::regenerate_parametrics` if the global data has a parametric curve (+20).
//! 3. `store_conic_and_spline_positions_list` (0x62e310) on the same three lists, if the global data has a spline
//!    (+28) or a conic (+32).
//!
//! `gdb` measured `b3_comsol_spline` at the abort counts 246 and 692 (the two `re_evaluate` calls): one call of
//! `apply_external_shape_change(false, true)` on the spline with the dependence CP in the state 4. It writes the four
//! control points into the curve, zeroes the transforms of the spline, and `output_changed_spline` gives
//! `DCM_spline_changed`, because the transform of a control point is not the identity. Then two fixed p nodes get
//! `update_locked_hp`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::nodes::{FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use crate::model::view::ApplyState;

/// The type bits of a set geometry (0x4000380): `regenerate_splines_and_conics` walks the members of such a node
/// (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;

/// Stop at a part of the regenerate of a spline that no scenario reaches.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) in the regenerate of a spline comes with task B.3 (part n)")
}

/// The index of the "computed" copy of a spline for the apply state `state` in `DCM2_spline::store_computed`
/// (0x5dd350): 1 for the states of the table `CSWTCH_119` (0xB99AE8, the states 2, 5, 6, 12, and 13, the same table
/// as `CSWTCH_115`), 2 for the states 7, 8, and 9, else 0. `DCM2_spline::set_from_computed` (0x5dd3b0) uses the same
/// map. O(1).
pub(super) fn computed_index(state: ApplyState) -> usize {
    if state.slot() == 2 {
        1
    } else if (7..=9).contains(&state.0) {
        2
    } else {
        0
    }
}

impl<F: Application> System<F> {
    /// The spline steps of `tidy_up` (0x6486b0, the decompiled lines 47 thru 65) on the partition `p`. The result is
    /// the result of [`Self::regenerate_all_splines_and_conics`]. O(n) in the geometries, plus the control points of
    /// each regenerated spline.
    ///
    /// With a parametric curve in the global data (+20), [`Self::regenerate_parametrics`] with the update type 0 runs
    /// on the unknown list, the resolved list, and the unresolved list.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::regenerate_all_splines_and_conics`], [`Self::regenerate_parametrics`], and
    /// [`Self::store_conic_and_spline_positions`].
    pub(crate) fn tidy_up_regenerate(&mut self, p: Id<Partition>) -> bool {
        let regenerated = self.regenerate_all_splines_and_conics(p, false, true);
        if self.partitions[p].global_data.parametrics != 0 {
            let q = &self.partitions[p];
            for list in [q.unknown, q.resolved, q.unresolved] {
                self.regenerate_parametrics(list, 0);
            }
        }
        self.store_conic_and_spline_positions(p);
        regenerated
    }

    /// `DCM2_idimension_system::regenerate_all_splines_and_conics(a1, a2)` (0x636040) of the partition `p`. O(n) in
    /// the geometries, plus the control points of each regenerated spline.
    ///
    /// With no spline (global data +28) and no conic (+32), the result is `true`. Else
    /// `DCM2_app_frustum_manager(true, globals byte +368)` sets a byte that the port does not keep (refer to
    /// [`Self::regenerate_during_compute`]). Then [`Self::regenerate_splines_and_conics`] on the unknown list, the
    /// resolved list, and the unresolved list. The result is the AND of the three results, and each call runs.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::regenerate_splines_and_conics`].
    pub(crate) fn regenerate_all_splines_and_conics(&mut self, p: Id<Partition>, a1: bool, a2: bool) -> bool {
        let data = &self.partitions[p].global_data;
        if data.splines == 0 && data.conics == 0 {
            return true;
        }
        let q = &self.partitions[p];
        let mut result = true;
        for list in [q.unknown, q.resolved, q.unresolved] {
            let r = self.regenerate_splines_and_conics(list, a1, a2);
            result &= r;
        }
        result
    }

    /// `regenerate_splines_and_conics(list, a1, a2)` (0x62edd0): slot 296 of each g node of `list`, from the head.
    /// The result is `false` if one call gives `false`. O(n) in the nodes, plus the control points of each
    /// regenerated spline.
    ///
    /// Slot 296 is `DCM2_g_node::regenerate_spline_or_conic` (0x2778c0), which calls slot 30 of the node data. The
    /// base node data (0x277120) gives `true`. A spline uses [`Self::spline_regenerate_spline_or_conic`], and a conic
    /// uses [`Self::conic_regenerate_spline_or_conic`].
    ///
    /// A set node gives the result of the same function on its member list (slot 26).
    ///
    /// # Panics
    ///
    /// For a relative transform node (the port keeps no member list for it, task B.5), and for the stops of the two
    /// regenerate functions.
    fn regenerate_splines_and_conics(&mut self, list: Id<NodeList<GNode>>, a1: bool, a2: bool) -> bool {
        let mut result = true;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let (kind, type_bit) = (self.geometry(g).kind, self.geometry(g).type_bit);
            if self.is_app_set(g) {
                let members = self.set_members_list(g);
                if !self.regenerate_splines_and_conics(members, a1, a2) {
                    result = false;
                }
                continue;
            }
            if type_bit & SET_TYPE_BITS != 0 {
                panic!(
                    "the members of a relative transform node in regenerate_splines_and_conics (0x62edd0) come with \
                     task B.5"
                );
            }
            let ok = match kind {
                GeometryKind::SPLINE => self.spline_regenerate_spline_or_conic(g, a1, a2),
                GeometryKind::CONIC => self.conic_regenerate_spline_or_conic(g, a1, a2),
                _ => true,
            };
            if !ok {
                result = false;
            }
        }
        result
    }

    /// `DCM2_spline_g_node_data::regenerate_spline_or_conic(a1, a2)` (0x99c990) of the spline `g`. O(n) in the
    /// control points.
    ///
    /// 1. `save_interp_vectors(false)` (0x98e450) calls `DCM2_ic_node::save_vector` on each interpolation condition
    ///    (the list +344, from the head): refer to [`Self::save_interp_vectors`].
    /// 2. If `a_regenerated_parametric(false)` is `false`, the result is `true`.
    /// 3. Else [`Self::apply_external_shape_change`] of the original of `g` (slot 62, then slot 59 of its node data).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::save_interp_vectors`] and [`Self::apply_external_shape_change`].
    pub(crate) fn spline_regenerate_spline_or_conic(&mut self, g: Id<GNode>, a1: bool, a2: bool) -> bool {
        self.save_interp_vectors(g);
        if !self.a_regenerated_parametric(g, false) {
            return true;
        }
        let original = self.split_original(g);
        self.apply_external_shape_change(original, a1, a2)
    }

    /// `DCM2_spline_g_node_data::save_interp_vectors(false)` (0x98e450) of the spline `g`: `DCM2_ic_node::save_vector
    /// (false)` (0x6228b0) on each condition, in the sequence of the list. O(m) in the m conditions.
    ///
    /// A condition with a g node (+104) gets the vector +80 from slot 50 (`value(1)`) of the g node: the cached
    /// position with the transform of the apply state. A condition with no g node and the duration 2 gets
    /// `DCM2_ic_node::measured_vector` (0x620410). Each other condition does not change.
    ///
    /// `gdb` measured the regenerate of `x2_comsol_spline` in the state 4: the vectors of the four conditions are the
    /// positions of their points.
    ///
    /// # Panics
    ///
    /// For a condition with no g node and the duration 2 (`measured_vector`, task B.3).
    pub(crate) fn save_interp_vectors(&mut self, g: Id<GNode>) {
        let n = self.spline(g).conditions.len();
        for i in 0..n {
            let c = self.spline(g).conditions[i];
            let Some(ic) = c.g_node else {
                assert!(
                    c.duration != 2,
                    "DCM2_ic_node::measured_vector (0x620410) in save_vector (0x6228b0) comes with task B.3"
                );
                continue;
            };
            let [x, y] = self.control_point_position(ic);
            let p = self.transformed_position(ic, Vec2::new(x, y));
            self.spline_mut(g).conditions[i].vector = [p.x, p.y];
        }
    }

    /// `DCM2_spline_g_node_data::apply_external_shape_change(a1, a2)` (0x99be20) of the spline `g`. O(n) in the
    /// control points and the p nodes of `g`, plus the solve of an INTERP spline.
    ///
    /// 1. `my_set(false)` gives no set in the port (refer to [`Self::my_set`]), thus the transform path of a spline in
    ///    a set (the decompiled label 25) does not occur.
    /// 2. Slot 52 (`an_interp_dependent_spline`) is the base function. The dependence CP (+40 is not 1) takes the
    ///    decompiled label 5: each control point (slot 33, [`Self::control_point`]) that is not null gives its
    ///    position with slot 169 (`value(true)`, [`Self::transformed_position`]), and slot 145 of the spline
    ///    ([`Self::spline_update_control_point`]) writes it into the curve. The result is `true`.
    /// 3. The dependence `INTERP` takes the decompiled label 39: [`Self::new_parameterisation`]. With `a1` the result
    ///    is `true`. Else [`Self::solve_interp_shape`] with `linear` false, and slot 145 writes each solved control
    ///    point into the curve with no test of the result. The result is `true` if the solve does not give
    ///    `NOT_SOLVED` (4).
    /// 3. In an apply state other than 0: `DCM2_g_node::zero_transforms(flag, true, true)` (0x8fd790), refer to
    ///    [`Self::zero_all_transforms`].
    /// 4. With `a2`: `update_scale_direction_from_set(true)` (0x9978d0) acts only on a spline in a set, then
    ///    [`Self::output_changed_spline`], then slot 45 of `g` (`update_cache(false, true, true, 0)`,
    ///    [`Self::update_g_cache`]), then slot 45 of the original (slot 62) if it is not `g`. Then
    ///    `gather_offset_tree(stack, true, false)` gives `g` only, and each fixed p node (+248 is 0) of the p node list
    ///    of the original (slot 27, +184), from the head, gets [`Self::update_locked_hp`].
    ///
    /// The geometry of a split child is a copy, whose slot 145 writes the curve of its original: refer to
    /// [`Self::spline_update_control_point`]. Measured with `gdb` in the CAD model of the seed 6870.
    ///
    /// `gdb` measured `b3_comsol_spline` (the abort counts 246 and 692): `a1` false, `a2` true, the state 4, the
    /// dependence 0, four control points, `zero_transforms(true, true)` with `zero_transform(true)` of the spline,
    /// one `DCM_spline_changed`, slot 45 of the spline, and two `update_locked_hp`. The return with `a2` false and the
    /// apply state 0 are from reading only. `gdb` measured the INTERP spline of `x2_comsol_spline` and of the CAD
    /// model of the seed 14025: `a1` false, `a2` true, the state 4, and the result 0 of the solve.
    ///
    /// # Panics
    ///
    /// For the stops of the called functions.
    pub(crate) fn apply_external_shape_change(&mut self, g: Id<GNode>, a1: bool, a2: bool) -> bool {
        let mut result = true;
        if self.spline(g).dependence == 1 {
            self.new_parameterisation(g);
            if !a1 {
                let (solved, points) = self.solve_interp_shape(g, false);
                result = solved != super::spline_solver::NOT_SOLVED;
                for (i, p) in points.into_iter().enumerate() {
                    self.spline_update_control_point(g, i, p);
                }
            }
        } else {
            let n = self.spline(g).control_nodes.len();
            for i in 0..n {
                let Some(cp) = self.control_point(g, i) else {
                    continue;
                };
                let [x, y] = self.control_point_position(cp);
                let p = self.transformed_position(cp, Vec2::new(x, y));
                self.spline_update_control_point(g, i, [p.x, p.y]);
            }
        }
        if self.globals.apply_state.0 != 0 {
            self.zero_all_transforms(g);
        }
        if !a2 {
            return result;
        }
        let _ = self.output_changed_spline(g);
        self.update_g_cache(g, true, 0);
        // Slot 45 of the original (slot 62) if it is not `g`, and the p nodes of the original.
        let original = self.split_original(g);
        if original != g {
            self.update_g_cache(original, true, 0);
        }
        if let Some(&list) = self.p_nodes.by_g.get(&original) {
            for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
                if self.p_nodes.nodes[p].fixed == FixedState::FIXED {
                    self.update_locked_hp(p);
                }
            }
        }
        result
    }

    /// `DCM2_g_node::zero_transforms(flag, true, true)` (0x8fd790 and its part 0x8fc980) of the spline `g` with a new
    /// flag: `DCM2_geometry::zero_transform(true)` (0x5b5620) of the geometry. With `true`, each of the five transform
    /// slots (+56 thru +280) becomes the identity (`set_identity`, which keeps the kind of the scale), and also the
    /// rigid concatenation (+336) and its copy (+344), if they exist. The parent and the children of a split node
    /// also get the function: the flag of the walk is on each node of the path, thus the walk reaches each node of the
    /// split family of `g` (the parents to the root and all their descendants). The zero is the same for each visit.
    /// O(n) in the split family.
    ///
    /// # Panics
    ///
    /// For the types 8 and 9 (`set_directed_identity`, task B.5).
    pub(crate) fn zero_all_transforms(&mut self, g: Id<GNode>) {
        for x in self.split_family(g) {
            self.zero_node_transforms(x);
        }
    }

    /// `DCM2_geometry::zero_transform(true)` (0x5b5620) of the geometry of one node of [`Self::zero_all_transforms`].
    /// O(1).
    ///
    /// # Panics
    ///
    /// For the types 8 and 9 (`set_directed_identity`, task B.5).
    fn zero_node_transforms(&mut self, g: Id<GNode>) {
        if matches!(self.geometry(g).kind.0, 8 | 9) {
            panic!(
                "the directed identity of a scalable set in DCM2_geometry::zero_transform (0x5b5620) comes with task \
                 B.5"
            );
        }
        let slots = &mut self.geometry_mut(g).slots;
        for slot in &mut slots.slots {
            slot.set_identity();
        }
        if let Some(r) = slots.rigid.as_mut() {
            r.set_identity();
        }
        if let Some(c) = slots.rigid_copy.as_mut() {
            c.set_identity();
        }
    }

    /// `DCM2_spline_g_node_data::output_changed_spline()` (0x990660) of the spline `g`. O(n) in the control points.
    ///
    /// Each control point (slot 33) that is not null gives the transform of its geometry in the apply state
    /// (`DCM2_geometry::transform`, 0x5b4480). The first transform that is not the identity to E (manager globals
    /// +104) and Lg (g2 globals +88) (`am_i_identity`) gives `DCM2_making_shape_change_callout` and
    /// [`Self::gm_apply_shape_change`]. The callout puts a descriptor on the system (+2728) for the time of the call,
    /// which only a call of the application from its callback reads.
    ///
    /// The dependence `INTERP` (slot 52) then tests the g node (`DCM2_ic_node::gnode`, +104) of each condition
    /// `ic_node(i)`, from 0, in the same way: a transform that is not the identity gives the callout.
    ///
    /// If all the transforms are the identity (the decompiled label 20): with n control points that is not 0, the
    /// control points of the curve are compared with the control points of a reference curve
    /// ([`Self::control_points_moved`]). The states 4, 5, 8, and 13 (the mask 0x2130) use "inter" (+2104, its plain
    /// control points at +2488) if the g2 globals byte +136 ([`super::Globals::prepare_undone`]) is clear. The other
    /// states, and these states with the byte set (LABEL_45), use "previous" (+2816, its plain control points at
    /// +3200). A moved control point gives the callout, else no callback occurs.
    ///
    /// Measured with `gdb` in the API model of seed 3441: `DCM_old_re_evaluate_mode` takes the incremental prepare of
    /// an evaluated partition, which sets the byte. The regenerate in the state 4 then compares the curve with
    /// "previous", and the control point 0 moved by 0.058.
    ///
    /// `gdb` measured `b3_comsol_spline`: the control point 2 (abort count 246) and the control point 1 (abort count
    /// 692) have a transform that is not the identity. In `x2_comsol_spline` (abort count 597), the four transforms
    /// of the `CubicBezier` are the identity, and the four lengths of the compare with "inter" in the state 4 are 0.
    /// The reference "previous" of the other states and a callout from the compare are from reading only: each
    /// measured callout came from a transform.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::control_points_moved`].
    ///
    /// The original gives no result. The result of the port is `true` if the callout ran.
    pub(crate) fn output_changed_spline(&mut self, g: Id<GNode>) -> bool {
        let r = self.globals.resolutions;
        let (state, lg) = (self.globals.apply_state, self.globals.linear_accuracy);
        let n = self.spline(g).control_nodes.len();
        let transformed = (0..n).any(|i| {
            self.control_point(g, i).is_some_and(|cp| {
                !self
                    .geometry(cp)
                    .slots
                    .read(state, r.angular, r.relative)
                    .am_i_identity(r.relative, lg)
            })
        });
        let conditions_transformed = || {
            self.spline(g).dependence == 1
                && (0..self.spline(g).conditions.len()).any(|i| {
                    self.ic_node(g, i).g_node.is_some_and(|ic| {
                        !self
                            .geometry(ic)
                            .slots
                            .read(state, r.angular, r.relative)
                            .am_i_identity(r.relative, lg)
                    })
                })
        };
        let moved = transformed || conditions_transformed() || {
            let spline = self.spline(g);
            let reference = if matches!(state.0, 4 | 5 | 8 | 13) && !self.globals.prepare_undone {
                &spline.inter
            } else {
                &spline.previous
            };
            n != 0 && self.control_points_moved(g, reference)
        };
        if moved {
            self.gm_apply_shape_change(g);
        }
        moved
    }

    /// The compare loops of `output_changed_spline` (0x990660, the decompiled labels 43 and 45): `true` if a control
    /// point i of the curve of `g` is not nearer than Lg (g2 globals +88) to the control point i of `reference`
    /// (`comisd` with `jbe`, thus a NaN length is a move). O(n) in the control points.
    ///
    /// The control point of the curve is slot 142 of the spline (`spline_control_point(i, false, true)`, 0x5db040):
    /// (w x, w y)/w of the "app-spl" (+520) if w > 0, else (0, 0). In a state other than 0, the original then applies
    /// the transform of the spline (`apply_transform_to`). [`Self::apply_external_shape_change`] calls this function
    /// after [`Self::zero_all_transforms`], thus that transform is the identity, and the length does not change.
    ///
    /// # Panics
    ///
    /// For a control point of `reference` with a weight other than 1.0: the plain control points of the original
    /// (the array of 16-byte vectors) are not in the port (task B.3).
    fn control_points_moved(&self, g: Id<GNode>, reference: &crate::model::spline::BsCurve) -> bool {
        let lg = self.globals.linear_accuracy;
        let curve = &self.spline(g).curve;
        let n = self.spline(g).control_nodes.len();
        (0..n).any(|i| {
            let [wx, wy, w] = curve.points[i];
            let current = if w > 0.0 { Vec2::new(wx / w, wy / w) } else { Vec2::ZERO };
            let [x, y, rw] = reference.points[i];
            assert!(
                rw == 1.0,
                "the plain control points of a rational spline in output_changed_spline (0x990660) come with task B.3"
            );
            crate::branch::jbe(lg, (current - Vec2::new(x, y)).length())
        })
    }

    /// `DCM2_gm_apply_shape_change(g, false)` (0x5c89d0) of the spline `g`: with the application frustum (the byte +32
    /// bit 0 of an application geometry), slot 52 of the frustum gives `DCM_spline_changed` with the application
    /// pointer of the spline (slot 10). O(r) in the deferred reads.
    ///
    /// The value reads of the geometries with no cache come before the callback in the original, thus the port sends
    /// them first ([`Self::send_frustum_reads`]). Found in the CAD model of the seed 870: the reads of
    /// `set_solved_statuses` (`DCM2_gm_box` and `DCM2_underdef_g_status_calc::calculate`) of a fixed part line come
    /// before `spline_changed` of `tidy_up` (`gdb`).
    ///
    /// # Panics
    ///
    /// For a system node, which has no application frustum (the result 1 with no callback, task B.3).
    pub(crate) fn gm_apply_shape_change(&mut self, g: Id<GNode>) {
        if self.system_node(g) {
            not_ported(
                "DCM2_gm_apply_shape_change of a spline with no application frustum",
                0x5c_89d0,
            );
        }
        let app = self.geometry(g).app;
        self.send_frustum_reads();
        self.app.spline_changed(app);
    }

    /// `DCM2_idimension_system::store_conic_and_spline_positions()` (0x634480) of the partition `p`: with a spline or a
    /// conic in the global data, `store_conic_and_spline_positions_list` (0x62e310) on the unknown list, the resolved
    /// list, and the unresolved list. Each spline that is its own original (slot 62) gets `DCM2_spline::store_computed`
    /// (0x5dd350): `DCM2_spl_2d::reload` (0x985b40, [`Self::reload_curve`]) of the "computed" copy of the apply state
    /// ([`computed_index`]). O(n) in the geometries, plus the control points of each spline.
    ///
    /// `gdb` measured the callers of `store_computed` in `b3_comsol_spline` and in the CAD model of the seed 11172:
    /// `tidy_up`, the end of `do_the_compute` (0x64b151 is a return address, the states 4, 5, and 12), and
    /// `compute_jiggled_from_solved` (the state 0 before the jiggled compute, and the state 4 after it).
    ///
    /// # Panics
    ///
    /// For a conic (`DCM2_conic::store_computed`, task B.3), and for the stops of [`Self::reload_curve`].
    pub(crate) fn store_conic_and_spline_positions(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        let index = computed_index(self.globals.apply_state);
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            // `DCM2_g_node_iter` (0x5f9970) walks the members of a set after the set, as in
            // `restore_conic_and_spline_positions_list` (0x62e3f0).
            for g in self.g_list_tree(list) {
                match self.geometry(g).kind {
                    GeometryKind::SPLINE if self.split_original(g) == g => {
                        let copy = self.reload_curve(g);
                        self.spline_mut(g).computed[index] = copy;
                    }
                    GeometryKind::CONIC if self.split_original(g) == g => self.conic_store_computed(g),
                    _ => {}
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::transform::Transform2d;
    use crate::system::spline_shape::tests::{comsol, processed, translation};

    #[test]
    fn the_computed_copy_follows_the_table_of_the_apply_state() {
        let index = |s: i32| computed_index(ApplyState(s));
        assert_eq!([0, 1, 3, 4, 10, 11].map(index), [0; 6]);
        assert_eq!([2, 5, 6, 12, 13].map(index), [1; 5]);
        assert_eq!([7, 8, 9].map(index), [2; 3]);
    }

    #[test]
    fn the_external_shape_change_writes_the_control_points_and_zeroes_all_transforms() {
        // The state 4 of the tidy up of b3_comsol_spline: the moved control point 2 is (3.5, 2.0).
        let (mut s, g, points) = comsol();
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[2]).slots.slots[0] = translation(0.5, 0.0);
        s.geometry_mut(g).slots.slots[0] = translation(9.0, 9.0);
        s.geometry_mut(g).slots.slots[2] = translation(1.0, 2.0);
        s.geometry_mut(g).slots.rigid = Some(translation(5.0, 6.0));
        assert!(s.apply_external_shape_change(g, false, true));
        assert_eq!(s.spline(g).curve.points[2], [3.5, 2.0, 1.0]);
        assert_eq!(s.spline(g).curve.points[1], [1.0, 2.0, 1.0]);
        let slots = &s.geometry(g).slots;
        assert!(slots.slots.iter().all(|t| *t == Transform2d::IDENTITY));
        assert_eq!(slots.rigid, Some(Transform2d::IDENTITY));
    }

    #[test]
    fn the_state_0_keeps_the_transforms_of_the_spline() {
        let (mut s, g, _) = comsol();
        s.globals.apply_state = ApplyState(0);
        s.geometry_mut(g).slots.slots[0] = translation(9.0, 9.0);
        assert!(s.apply_external_shape_change(g, false, false));
        assert_eq!(s.geometry(g).slots.slots[0], translation(9.0, 9.0));
    }

    #[test]
    fn the_compare_finds_a_control_point_that_moved_from_the_reference_curve() {
        let (mut s, g, _) = comsol();
        let reference = s.spline(g).curve.clone();
        assert!(!s.control_points_moved(g, &reference));
        s.spline_mut(g).curve.points[1] = [1.0, 2.001, 1.0];
        assert!(s.control_points_moved(g, &reference));
        // A NaN length is a move. The length of (NaN, 0) is NaN, but the length of (0, NaN) is 0 (`maxsd`).
        s.spline_mut(g).curve.points[1] = [f64::NAN, 2.0, 1.0];
        assert!(s.control_points_moved(g, &reference));
        s.spline_mut(g).curve.points[1] = [1.0, f64::NAN, 1.0];
        assert!(!s.control_points_moved(g, &reference));
    }

    #[test]
    fn the_output_compares_with_inter_in_the_state_4_and_with_previous_in_the_state_1() {
        let (mut s, g, points) = comsol();
        let curve = s.spline(g).curve.clone();
        let spline = s.spline_mut(g);
        (spline.inter, spline.previous) = (curve.clone(), curve);
        s.spline_mut(g).previous.points[1] = [1.0, 3.0, 1.0];
        s.globals.apply_state = ApplyState(4);
        assert!(!s.output_changed_spline(g));
        s.globals.apply_state = ApplyState(1);
        assert!(s.output_changed_spline(g));
        // A control point with a transform that is not the identity gives the callout before the compare.
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[2]).slots.slots[0] = translation(0.5, 0.0);
        assert!(s.output_changed_spline(g));
    }

    #[test]
    #[should_panic(expected = "the plain control points of a rational spline in output_changed_spline (0x990660)")]
    fn a_rational_reference_curve_stops() {
        let (mut s, g, _) = comsol();
        s.spline_mut(g).inter.points[0][2] = 2.0;
        let reference = s.spline(g).inter.clone();
        let _ = s.control_points_moved(g, &reference);
    }

    #[test]
    fn only_a_regenerated_spline_gets_the_external_shape_change() {
        let (mut s, g, points) = comsol();
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[1]).slots.slots[0] = translation(0.5, 0.0);
        s.fix(g);
        assert!(s.spline_regenerate_spline_or_conic(g, false, true));
        assert_eq!(s.spline(g).curve.points[1], [1.0, 2.0, 1.0]);
        let (mut s, g, points) = comsol();
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[1]).slots.slots[0] = translation(0.5, 0.0);
        assert!(s.spline_regenerate_spline_or_conic(g, false, true));
        assert_eq!(s.spline(g).curve.points[1], [1.5, 2.0, 1.0]);
    }

    #[test]
    fn the_store_copies_the_curve_into_the_copy_of_the_state_and_the_regenerate_needs_a_spline_count() {
        let (mut s, g, points) = comsol();
        let p = s.partition_of(g);
        // With no spline in the global data, the two steps do nothing. The add reloads the computed copies.
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[1]).slots.slots[0] = translation(0.5, 0.0);
        let added = s.spline(g).curve.clone();
        assert!(s.tidy_up_regenerate(p));
        assert_eq!(s.spline(g).curve.points[1], [1.0, 2.0, 1.0]);
        assert_eq!(s.spline(g).computed[0], added);
        // With the spline counted, the walk of the lists regenerates the spline, then the store copies the curve.
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.tidy_up_regenerate(p));
        assert_eq!(s.spline(g).curve.points[1], [1.5, 2.0, 1.0]);
        assert_eq!(s.spline(g).computed[0], s.spline(g).curve);
        s.globals.apply_state = ApplyState(5);
        s.spline_mut(g).curve.points[1] = [7.0, 8.0, 1.0];
        s.store_conic_and_spline_positions(p);
        assert_eq!(s.spline(g).computed[1], s.spline(g).curve);
        assert_ne!(s.spline(g).computed[0], s.spline(g).curve);
    }

    #[test]
    fn the_erase_of_the_system_dimensions_releases_and_erases_the_p_nodes_of_the_spline() {
        // The reset of b3_comsol_spline: the PARAMETER_VALUE d node releases the p node (+120 = null), and the second
        // bond of the implied COINCIDENT erases it. Then the clean up of the spline loses the DEPENDENCE bonds.
        let (mut s, g, points, coincidents) = processed();
        let p = s.partition_of(g);
        let list = s.partitions[p].system_dimensions;
        let values: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .filter(|&d| s.d_nodes[d].kind.0 == 46)
            .collect();
        assert_eq!(values.len(), 2);
        let released = s
            .release_parameter_value_p_node(values[0])
            .expect("a p node with the bond +120");
        assert_eq!(s.p_nodes.nodes[released].parameter_bond, None);
        assert_eq!(s.release_parameter_value_p_node(values[0]), None);
        assert!(
            s.p_nodes
                .by_bond
                .keys()
                .any(|&h| coincidents.contains(&s.bonds[h].d_node))
        );
        s.erase_system_dimensions(p);
        assert!(s.p_nodes.by_bond.is_empty());
        assert!(s.spline(g).control_bonds.iter().any(Option::is_some));
        s.spline_null_system_pointers(g);
        assert!(s.spline(g).control_bonds.iter().all(Option::is_none));
        assert_eq!(
            (0..4).map(|i| s.control_point(g, i)).collect::<Vec<_>>(),
            points.iter().copied().map(Some).collect::<Vec<_>>()
        );
    }

    #[test]
    fn the_output_of_an_end_with_a_help_point_source_makes_no_callback() {
        let (mut s, _, _, coincidents) = processed();
        let state = s.globals.apply_state;
        for &d in &coincidents {
            let v = crate::system::nodes::VNode::D(d);
            let before = s.d_nodes[d].data.parameters[0].expect("a help parameter");
            s.output_parameter_end(v, 0);
            let after = s.d_nodes[d].data.parameters[0].expect("a help parameter");
            assert_eq!(after.help.base, before.help.parameter(state, true));
        }
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_help_points_of_the_locked_ends_of_the_spline_do_not_change() {
        // The two implied COINCIDENT nodes of b3_comsol_spline at the abort count 246: the result 1, and the locked
        // help parameter does not change.
        let (mut s, g, _, coincidents) = processed();
        s.globals.apply_state = ApplyState(4);
        assert!(s.apply_shape_change(g, true, 0, true, false));
        for &d in &coincidents {
            let before = s.d_nodes[d].data.parameters[0].expect("a help parameter on the spline");
            s.update_help_data(d, true, 0.0);
            let after = s.d_nodes[d].data.parameters[0].expect("a help parameter on the spline");
            assert_eq!(after, before);
            assert_eq!((after.help.dword_28, after.help.dword_32, after.mask & 1), (1, 0, 1));
        }
    }
}
