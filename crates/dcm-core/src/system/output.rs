//! The output of a partition after a solve: `App_outputter::execute` (0x634fe0, notes sections 75, 76, and 106).
//!
//! The order: the transforms of the unknown, the resolved, and the unresolved list, then the g statuses of the
//! same lists, then the d statuses of the dimension list. Each list goes from its head.

use dcm_types::enums::DNodeStatus;
use dcm_types::ffi;

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::status::convert_not_consistent;
use crate::model::view::ApplyState;
use crate::options::keys;

/// The key of option 1038200 (`FVTK_FRUSTUM_MODE`): it stops each output callback.
const VTK_FRUSTUM_MODE: i32 = 1_038_200;

/// The type bits of the geometries that get `set_radius` in `DCM2_gm_apply_transform` (0x5c1e40): the circle (bit
/// 2) and the fixed-radius circle (bit 10).
const CIRCLE_TYPES: u32 = 0x404;

/// `DCM2_not_changed_conversion` (0x561160): for the versions 400 and 410 (400 + 10 · index ≤ 419), the d
/// statuses 1, 2, and 9 become 10 (`D_NOT_CHANGED`).
#[must_use]
pub fn convert_not_changed(version_index: i32, status: i32) -> i32 {
    if 400 + 10 * version_index <= 419 && matches!(status, 1 | 2 | 9) {
        10
    } else {
        status
    }
}

impl<F: Application> System<F> {
    /// The output of one partition: `App_outputter::execute` (0x634fe0) for the nodes of the slice. `sel` is the
    /// selector (partition +2820): it selects the previous status that the change tests read.
    pub fn output_partition(&mut self, p: Id<Partition>, sel: bool) {
        self.notify_inversions_to_application(p, sel);
        self.output_help_points(p);
        self.output_all_transforms(p);
        self.output_all_g_statuses(p, sel);
        self.output_d_statuses(p, sel);
        // 0x634fe0 sends the e statuses (line 30 of the decompiled text) before the pattern values (lines 32 to 34).
        self.output_e_statuses(p, sel);
        self.output_all_pattern_values(p);
        self.output_winding_angles(p);
        if p == self.main {
            self.output_high_level_statuses();
        }
        if self.globals.cache_status != 4 {
            self.globals.cache_status = 4;
        }
    }

    /// The first step of `App_outputter::execute` (0x634fe0): `DCM2_g_node_list::apply` (0x72d110) of
    /// `DCM2_notify_inversions_to_application` (0x461940) on the resolved list (+72). `DCM2_g_node_iter` walks the
    /// members of a set after the set ([`Self::g_list_tree`]). `sel` is the last-status selector. O(n + b) in the
    /// nodes and their bonds, plus the root updates.
    ///
    /// The function acts only on a circle (the types 2 and 12):
    ///
    /// - With the status 11, 12, or 13 (`DCM2_s_node::status`, [`Self::s_status`]): `DCM2_apply_inversions`
    ///   (0x461700). It sends `circle_inverted` for an inverted circle, and `circle_just_inverted` if
    ///   `DCM2_geometry::just_inverted(sel)` (0x663920) is true. Else it does nothing. The manager globals byte +371
    ///   (a PGM flag) is 0 in the port.
    /// - Else `DCM2_geometry::revert_inversion_flag` (0x663710). Then `DCM2_dynamic_root_update`
    ///   ([`Self::d_dynamic_root_update`]) of the d node of each bond (+168), from the head. Thus the update can read
    ///   a line with no cache at the other end.
    ///
    /// Measured with `gdb`:
    ///
    /// - The CAD model of the seed 5549 (size 30): the update of a failed circle with a TANGENT to a part child reads
    ///   the line four times (`DCM2_r_l_p` of `DCM2_centres_have_swapped`).
    /// - The wide model of the seed 12031 (size 30): the root update of a renormalised d node calls
    ///   `compute_dimension_data` (0x401180), whose `DCM2_rigid_set_g_root` reads a part child.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_dynamic_root_update`].
    pub(crate) fn notify_inversions_to_application(&mut self, p: Id<Partition>, sel: bool) {
        for g in self.g_list_tree(self.partitions[p].resolved) {
            let kind = self.geometry(g).kind;
            if kind != GeometryKind::CIRCLE && kind != GeometryKind::FIXED_RADIUS_CIRCLE {
                continue;
            }
            if matches!(self.s_status(g), 11..=13) {
                // `DCM2_apply_inversions` (0x461700): the application frustum of a geometry that is not internal
                // (`DCM2_geometry_freedom::app_frustum`, bit 0 of +32). The PGM frustum is off in the port.
                let geometry = self.geometry(g);
                let (app, frustum) = (geometry.app, !geometry.internal);
                let (inverted, just) = (geometry.inverted(), geometry.just_inverted(sel));
                if inverted && frustum {
                    self.app.circle_inverted(app);
                }
                if just && frustum {
                    self.app.circle_just_inverted(app);
                }
                continue;
            }
            self.discard_inversions(g);
        }
    }

    /// `DCM2_discard_inversions(g)` (0x461910): `DCM2_geometry::revert_inversion_flag` (0x663710), then
    /// `DCM2_dynamic_root_update` ([`Self::d_dynamic_root_update`]) of the d node of each bond (+168), from the head.
    /// O(b) in the bonds, plus the root updates.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_dynamic_root_update`].
    pub(crate) fn discard_inversions(&mut self, g: Id<GNode>) {
        self.geometry_mut(g).revert_inversion_flag();
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            self.d_dynamic_root_update(d);
        }
    }

    /// `output_all_transforms()` (0x634db0): `DCM2_gm_apply_transform` (0x5c1e40) for each node of the unknown, the
    /// resolved, and the unresolved list. Then the last apply-transforms state is kept, and the state becomes 0.
    ///
    /// The three list walks (`DCM2_g_node_list::apply_transform`, 0x729700, `update_internal_geometry`, 0x7292c0, and
    /// `store_offset_distances`, 0x729650) walk the member list of a set (slot 26) after the set
    /// ([`Self::g_list_tree`]).
    pub(crate) fn output_all_transforms(&mut self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        let lists = [partition.unknown, partition.resolved, partition.unresolved];
        // `DCM2_g_node_list::output_copy_transforms` (0x729780) on the three lists: slot 305 of each node, which only a
        // copy node changes.
        for list in lists {
            for node in self.g_list_tree(list) {
                self.output_copy_transform(node);
            }
        }
        for list in lists {
            for node in self.g_list_tree(list) {
                if self.is_public_variable(node) {
                    self.output_public_variable(node);
                    continue;
                }
                // `DCM2_g_node_list::apply_transform` (0x729700) skips an offset node (slot 12 of its node data): the
                // node of its base sends its data ([`Self::output_offset_tree`]).
                if self.g_nodes[node].offset_parent.is_some() {
                    continue;
                }
                if self.is_external_equal_dist(node) {
                    self.output_external_equal_dist(node);
                    continue;
                }
                self.apply_transform_output(node);
                self.spline_apply_current_transform_to_cache(node);
            }
        }
        // `update_internal_freedoms` (option 1038200 off gives `true`), then `DCM2_g_node_list::update_internal_geometry`
        // (slot 204 of each node) on the three lists.
        if !self.globals.options.flag(VTK_FRUSTUM_MODE) {
            for list in lists {
                for node in self.g_list_tree(list) {
                    self.update_internal_geometry(node);
                }
            }
        }
        // `DCM2_g_node_list::store_offset_distances` (0x729650) on the three lists: slot 205 of each node, which only
        // an offset node changes (`DCM2_offset_g_node_data::store_offset_distance`, 0x769b40).
        for list in lists {
            for node in self.g_list_tree(list) {
                self.store_offset_distance(node);
            }
        }
        if self.globals.cache_status != 4 {
            self.globals.cache_status = 4;
        }
        self.globals.last_apply_state = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
    }

    /// The spline part of `DCM2_spline_g_node_data::apply_transform()` (node data slot 22, 0x988df0) after the base
    /// function: with the manager globals byte +32 clear (always in the port) and a spline that is not a regenerated
    /// parametric (`a_regenerated_parametric(false)`), slot 148 of the geometry. For a `DCM2_spline` that is
    /// `apply_current_transform_to_cache` (0x5dbe90): the transform T of the present state
    /// (`DCM2_geometry::transform`) goes into the curve with `DCM2_spl_2d::apply` (0x984250). Each control point
    /// (x, y, w) becomes (w·x′, w·y′, w), with (x′, y′) = `DCM2_transform_2d::apply(x/w, y/w)` (0xb18e00, no
    /// tolerance). The `DCM2_copy_geometry` of a split child has the base slot 148 with no body. O(n) in the control
    /// points.
    ///
    /// Measured with `gdb` and a hardware watchpoint in the `pgm` seed 168: the first write of the control point 0 of
    /// the spline after the start is this function in the output of `DCM_evaluate`. The port keeps a copy of the curve
    /// in each node of the split family, thus each copy gets the write (as `spline_update_control_point` does).
    fn spline_apply_current_transform_to_cache(&mut self, node: Id<GNode>) {
        let geometry = self.geometry(node);
        if geometry.spline.is_none() || geometry.original.is_some() || self.a_regenerated_parametric(node, false) {
            return;
        }
        let r = &self.globals.resolutions;
        let t = geometry.slots.read(self.globals.apply_state, r.angular, r.relative);
        for g in self.split_family(node) {
            let Some(spline) = self.geometry_mut(g).spline.as_deref_mut() else {
                continue;
            };
            for point in &mut spline.curve.points {
                let [x, y, w] = *point;
                let v = t.apply(d3u::geom::Vec2::new(x / w, y / w));
                *point = [w * v.x, w * v.y, w];
            }
        }
    }

    /// `DCM2_external_equal_dist::apply_transform()` (slot 207, 0x4bddb0) of a size. O(1).
    ///
    /// Without option 1038200 (the manager globals byte +32 is 0), the transform t of the scalar freedom in the
    /// apply-transforms state sends `size_transform(ag, t)` (frustum slot 120) if the linear accuracy is not more than
    /// |t| (the `ja` at 0x4bde44: a NaN sends the callback). The start value does not change: the next refresh asks
    /// `size_start_value`.
    fn output_external_equal_dist(&self, node: Id<GNode>) {
        if self.globals.options.flag(VTK_FRUSTUM_MODE) {
            return;
        }
        let es = self.equal_size(node);
        let t = crate::model::scalar_freedom::transform(&es.transforms, self.globals.apply_state);
        if crate::branch::jbe(self.globals.linear_accuracy, t.abs()) {
            self.app.size_transform(self.geometry(node).app, t);
        }
    }

    /// `DCM2_gm_apply_transform` (0x5c1e40) for a point, a line, a circle, or an ellipse: the callback `transform`
    /// unless the selected transform moves nothing to the tolerances (10ε for the rotation, the linear accuracy for the
    /// translation). Then the callback `set_radius` with the transformed radius, if offset 1 is not zero to the
    /// tolerance and the type bit has a bit of 0x404 (a circle or a fixed-radius circle). An ellipse gets its radii
    /// from `System::output_ellipse_radii`.
    ///
    /// `DCM2_g_node_data::apply_transform` (0x5deb90, slot 207 of the g node) calls `DCM2_gm_apply_transform` only if
    /// these four conditions are true:
    ///
    /// - Slot 55 (`system(false)`) is false. An internal geometry, as a drag partner, gives true.
    /// - The type bits (+28) have no bit of 0xA703800 ([`super::nodes::Geometry::is_not_geometry`]).
    /// - Slot 316 (`part_parent`) gives the node itself. Thus a part child sends no transform.
    /// - The type (+24) is not 16 or 17 (the linear and the circular pattern, the test at 0x5dec04). Thus a pattern
    ///   node sends no transform, also if the solve turned it (`cad_7895_30`, measured with `gdb`: the original calls
    ///   `DCM2_gm_apply_transform` for the types 0 and 1 only). A second measurement in the CAD seed 16929 gives no call
    ///   for a geometry of the type 16.
    fn apply_transform_output(&self, node: Id<GNode>) {
        let g = &self.g_nodes[node];
        let kind = self.geometries[g.geometry].kind;
        if self.geometries[g.geometry].is_not_geometry()
            || g.part_parent.is_some()
            || matches!(kind, GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN)
            || self.globals.options.flag(VTK_FRUSTUM_MODE)
        {
            return;
        }
        // `DCM2_g_node_data::apply_transform` calls `DCM2_gm_apply_transform(geometry, a2, false)` for the bit 0 of
        // the frustum word +32, then `(geometry, a2, true)` for the bit 1.
        if self.geometries[g.geometry].pgm.frustum {
            self.apply_pgm_transform_output(node);
            return;
        }
        if self.geometries[g.geometry].internal {
            return;
        }
        let r = &self.globals.resolutions;
        let t = self.geometries[g.geometry]
            .slots
            .read(self.globals.apply_state, r.angular, r.relative);
        let tol_l = self.globals.linear_accuracy;
        if kind == GeometryKind::RELATIVE_TRANSFORM {
            // The type 26 of `DCM2_gm_apply_transform` (0x5c1e40): a transform of the offsets and the scale only with
            // a code (+448, slot 184 `relative_transform_type`) that is not 1 sends nothing. Else the callback gets
            // the relative transform of the geometry (`DCM2_geometry::relative_transform(true)`, 0x94a6a0), not the
            // transform of the state. Measured in the API model of the seed 1691: the transform of the node after its
            // instance marker is the translation (1, 2), not the change (0.5, 0.5) from its start.
            let code = self.geometries[g.geometry]
                .relative_transform
                .map_or(0, |data| data.code);
            if t.am_i_offset_and_scale_only(r.relative, tol_l) && code != 1 {
                return;
            }
            let (matrix, ..) = self.relative_transform_of(node).output(r.relative, tol_l);
            self.app.transform(self.geometries[g.geometry].app, &matrix);
            return;
        }
        // A scalable or a uni-scalable set (the types 7 and 8) gets `scale_transform(λ1)`, and a bi-scalable set (the
        // type 9) `bi_scale_transform(λ1, λ2)`, if the scale of T is not the identity to 10ε (slot 17 of the scale,
        // with a scale of the kind 0 as the identity). λ1 and λ2 are `scale_transform1` and `scale_transform2`
        // (0x5b45f0) of the geometry (`DCM2_frustum_wrapper::scale_transform`, 0x55e200, and `bi_scale_transform`,
        // 0x55e130).
        let scaled = t.scale.kind() != 0 && !t.scale.is_identity(r.relative);
        let slots = &self.geometries[g.geometry].slots;
        let app = self.geometries[g.geometry].app;
        match kind.0 {
            7 | 8 if scaled => {
                self.app
                    .scale_transform(slots.scale_transform1(self.globals.apply_state, r.angular), app);
            }
            9 if scaled => {
                let state = self.globals.apply_state;
                let (lambda1, lambda2) = (
                    slots.scale_transform1(state, r.angular),
                    slots.scale_transform2(state, r.angular),
                );
                self.app.bi_scale_transform(lambda1, lambda2, app);
            }
            _ => {}
        }
        if !t.am_i_offset_and_scale_only(r.relative, tol_l) {
            let (matrix, ..) = t.output(r.relative, tol_l);
            self.app.transform(self.geometries[g.geometry].app, &matrix);
        }
        if self.geometries[g.geometry].kind == GeometryKind::ELLIPSE {
            self.output_ellipse_radii(node, &t);
        } else if !t.am_i_zero_offset_1(tol_l) && self.geometries[g.geometry].type_bit & CIRCLE_TYPES != 0 {
            // `DCM2_frustum_wrapper::set_radius` (0x55cf50) reads geometry slot 54 with `true`.
            self.app
                .set_radius(self.geometries[g.geometry].app, self.circle_radius(node, true));
        }
        self.output_offset_tree(node);
    }

    /// `DCM2_circle::circle_radius(transformed)` (slot 54, 0x5b8b40): the cached radius (+440). With `transformed`
    /// and an apply-transforms state that is not 0, `apply_tr_offset_1_to` (0x5b86d0) adds offset 1 of the selected
    /// transform if it is not 0.0 (`ucomisd` with `jp` and `jnz`: a NaN adds). The sum is `offset + radius`.
    ///
    /// Manager globals byte +146 is 0, thus the PGM path (`DCM2_geometry::circle_radius`) does not occur.
    ///
    /// # Panics
    ///
    /// If the node is not a circle with a cache: a fixed-radius circle (type 12) or a circle with option 10000 off.
    /// A circle of the slice has its cache.
    #[must_use]
    pub fn circle_radius(&self, node: Id<GNode>, transformed: bool) -> f64 {
        let Some(GeometryValue::Circle { radius, .. }) = self.cached_value(node) else {
            panic!(
                "the radius of a type {} geometry with no circle cache comes with the task of the fixed-radius circle",
                self.geometry(node).kind.0
            );
        };
        if transformed {
            self.transformed_radius(node, radius)
        } else {
            radius
        }
    }

    /// `output_all_g_statuses()` (0x634f20) and `DCM2_g_node_data::output_status(sel)` (0x5de910): the status
    /// callbacks of each application node of the three g lists, from the head. A node sends its statuses only if slot
    /// 55 (`system(false)`) is false and slot 316 (`part_parent`) gives the node itself: thus a part child sends none.
    /// The p node list of the node sends its callbacks between the two callbacks of the node
    /// ([`Self::p_node_list_output_status`]).
    ///
    /// A spline has its own node data function (`DCM2_spline_g_node_data::output_status`, 0x989300): after the base
    /// function, it calls `spline_status(ag)` (frustum slot 53, 0x54de00) if the status of one of its interpolation
    /// conditions changed ([`Self::spline_output_status`]). It tests slot 55, but not slot 316, thus a spline that is
    /// a part child also gets this part. Measured in `cb_spline_status` and `x2_comsol_spline`.
    pub(crate) fn output_all_g_statuses(&mut self, p: Id<Partition>, sel: bool) {
        let partition = &self.partitions[p];
        let lists = [partition.unknown, partition.resolved, partition.unresolved];
        for list in lists {
            self.g_list_output_status(list, sel);
        }
    }

    /// `DCM2_g_node_list::output_status(sel, false)` (0x729c50): the status callbacks of each application node of
    /// `list`, from the head, as in [`Self::output_all_g_statuses`]. O(n) in the nodes and their p nodes.
    ///
    /// The member list of a set (slot 26) gets the same function with the argument `false` after the status of the
    /// set: its nodes get no slot 330 (the spline part, [`Self::spline_output_status`]).
    pub(crate) fn g_list_output_status(&mut self, list: Id<crate::model::list::NodeList<GNode>>, sel: bool) {
        self.g_list_output_status_with(list, sel, true);
    }

    /// `DCM2_g_node_list::output_status(sel, a2)` (0x729c50). O(n) in the nodes, their members, and their p nodes.
    fn g_list_output_status_with(&mut self, list: Id<crate::model::list::NodeList<GNode>>, sel: bool, a2: bool) {
        for node in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let g = &self.g_nodes[node];
            // Slot 55 (`system(false)`) reads `DCM2_geometry_freedom::internal` (`+32 == 0`): a geometry of the PGM
            // interface sends its statuses.
            if !self.geometries[g.geometry].internal_word() && g.part_parent.is_none() {
                if g.t_node.is_some() {
                    // Slot 208 of an external t node (a parameter node of the application) sends `p_status`.
                    super::t_nodes::t_node_stop(
                        "the p_status of an external t node (slot 208 of DCM2_t_node)",
                        0x72_9c50,
                    );
                }
                self.output_g_status(node, sel);
            }
            if let Some(members) = self.g_nodes[node].app_set.as_deref().map(|d| d.members) {
                self.g_list_output_status_with(members, sel, false);
            }
            if a2 && !self.geometries[self.g_nodes[node].geometry].internal_word() {
                self.spline_output_status(node, sel);
            }
        }
    }

    /// `DCM2_g_node_data::output_status(sel)` (0x5de910) of a node that is not internal and not a part child: the
    /// callback of the status, the callbacks of the p node list, and the callback of the under-defined status. O(n) in
    /// the p nodes of the node.
    pub(crate) fn output_g_status(&self, node: Id<GNode>, sel: bool) {
        let g = &self.g_nodes[node];
        let k = if sel { 0 } else { 1 };
        let (old, old_under) = (g.previous_status[k], g.previous_underdefined[k]);
        let (status, under, ag) = (g.status, g.underdefined, self.geometries[g.geometry].app);
        if old != status && self.is_public_variable(node) {
            self.change_v_status(old, status, ag);
        } else if old != status {
            self.change_status(old, status, ag);
        }
        self.p_node_list_output_status(node, sel);
        if old_under != under {
            self.change_underdefined_status(old_under, under, ag);
        }
    }

    /// `DCM2_high_level_pgm_d_node_list::output_status(version, sel)` (0x80de10) on the high-level list of the main
    /// partition (+2392), from the head, after the winding angles. O(n) in the high-level nodes.
    ///
    /// Each node has the base slot 48 (`DCM2_high_level_pgm_d_node::output_status`, inline): with the old status
    /// +224 and the new status +216, converted for the status version (option 10060), and with no change test,
    /// `DCM2_frustum_wrapper::d_status` (0x5603e0) sends slot 50 of the profile manager with the application pointer
    /// (+312), then the `d_status` of the application frustum with the frustum pointer (+320), each if it is not null.
    ///
    /// # Panics
    ///
    /// For a high-level node with an application pointer and no profile manager: the original calls a null pointer.
    pub(crate) fn output_high_level_statuses(&self) {
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        let convert = |v: i32| convert_not_changed(version, convert_not_consistent(version, v));
        for &h in &self.pgm.order {
            let node = &self.pgm.nodes[h];
            let (old, new) = (convert(node.previous_status[1]), convert(node.status));
            if !node.app.is_null() {
                let manager = self
                    .pgm
                    .manager
                    .clone()
                    .expect("a high-level PGM d node has the profile manager of the PGM");
                manager.d_status(old, new, node.app);
            }
            if !node.frustum.is_null() {
                let status = |v: i32| {
                    DNodeStatus::try_from(ffi::d_node_status(v)).expect("the status maps give the values 0 to 11 only")
                };
                self.app.d_status(status(old), status(new), node.frustum);
            }
        }
    }

    /// `DCM2_d_node_list::output_status(sel)` (0x72de40), then `DCM2_r_node_list::output_status(sel)` (0x72ece0),
    /// each with `DCM2_v_node::output_status` (0xb858b0): the callback `d_status` of each d node, then of each r node,
    /// with a change, from the head of each list. The wrapper converts the two values for the status version. O(n)
    /// nodes.
    pub(crate) fn output_d_statuses(&self, p: Id<Partition>, sel: bool) {
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        let convert = |v: i32| {
            let v = convert_not_changed(version, convert_not_consistent(version, v));
            DNodeStatus::try_from(ffi::d_node_status(v)).expect("the status maps give the values 0 to 11 only")
        };
        // `DCM2_dimension_data::status` (0x3846d0) calls the wrapper only with an application pointer. The wrapper
        // (0x5602c0) calls slot 50 of the profile manager for the flag 0x20 of the data (+120).
        let output = |previous: [i32; 2], status: i32, app: dcm_types::AppPtr, data_flags: u32| {
            let old = previous[usize::from(!sel)];
            if old != status && !app.is_null() {
                if data_flags & crate::model::dimension::flags::VALUE_ARGUMENT != 0 {
                    self.pgm_frustum_manager(0x56_02c0)
                        .d_status(convert(old) as i32, convert(status) as i32, app);
                } else {
                    self.app.d_status(convert(old), convert(status), app);
                }
            }
        };
        let list = self.partitions[p].dimensions;
        for node in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let d = &self.d_nodes[node];
            output(d.previous_status, d.status, d.app, d.data.flags);
        }
        if let Some(list) = self.partitions[p].radii {
            for node in nodes_of(&self.r_nodes, &self.r_lists, list) {
                let r = &self.r_nodes[node];
                output(r.previous_status, r.status, r.app, r.data.flags);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    #[test]
    fn the_output_sends_the_transform_then_the_statuses() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(9, (DType::Distance, 10.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.fix(g1);
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.app.take_log();
        // The state of a solve in the normal pass: slot 0 holds the move of the free point to (6, 8).
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(g2).slots.slots[0].set_translation(Vec2::new(3.0, 4.0));
        s.g_nodes[g2].status = 11;
        s.g_nodes[g2].underdefined = 16;
        s.d_nodes[d].status = 11;
        let main = s.main;
        s.output_partition(main, false);
        assert_eq!(
            s.app.take_log(),
            [
                "transform(2, [[1.0, 0.0, 3.0], [-0.0, 1.0, 4.0], [0.0, 0.0, 1.0]])",
                "g_status(0, 11, 2)",
                "new_underdefined_status(0, 16, 2)",
                "d_status(0, 11, 9)"
            ]
        );
        assert_eq!(
            (s.globals.apply_state, s.globals.last_apply_state),
            (ApplyState(0), ApplyState(4))
        );
        assert_eq!(s.globals.cache_status, 4);
    }

    #[test]
    fn a_radius_change_sends_set_radius_after_the_transform_and_the_r_status_after_the_d_statuses() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Circle([3.0, 0.0], 1.0));
        app.dimensions.insert(9, (DType::Distance, 4.0));
        app.dimensions.insert(10, (DType::Radius, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        let d = s.add_d(AppPtr::from_addr(9), p, c).expect("a distance");
        s.fix(p);
        s.app.take_log();
        // The state of a solve in the normal pass: slot 0 moves the circle by (1, 0) and adds 1.0 to its radius.
        s.globals.apply_state = ApplyState(4);
        let slot = &mut s.geometry_mut(c).slots.slots[0];
        slot.set_translation(Vec2::new(1.0, 0.0));
        slot.offset_1 = 1.0;
        assert_eq!(s.circle_radius(c, true), 2.0);
        assert_eq!(s.circle_radius(c, false), 1.0);
        s.d_nodes[d].status = 11;
        s.r_nodes[r].status = 11;
        let main = s.main;
        s.output_partition(main, false);
        assert_eq!(
            s.app.take_log(),
            [
                "transform(2, [[1.0, 0.0, 1.0], [-0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])",
                "set_radius(2, 2)",
                "d_status(0, 11, 9)",
                "d_status(0, 11, 10)"
            ]
        );
        // In the state 0, the radius has no transform.
        assert_eq!(s.circle_radius(c, true), 1.0);
    }

    /// `DCM2_notify_inversions_to_application` (0x461940) of the output: a circle of the resolved list with an internal
    /// status other than 11, 12, and 13 reverts its inversion flag. A circle of the unknown list does not change.
    #[test]
    fn the_output_reverts_the_inversion_of_a_resolved_circle_that_is_not_solved() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Circle([3.0, 0.0], 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let [c1, c2] = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a circle"));
        let main = s.main;
        let resolved = Some(s.partitions[main].resolved);
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, c1, resolved, None);
        for c in [c1, c2] {
            s.geometry_mut(c).inversion_376 = 4;
        }
        s.output_partition(main, false);
        assert_eq!(s.geometry(c1).inversion_376, 0);
        assert_eq!(s.geometry(c2).inversion_376, 4);
    }

    #[test]
    fn the_inversion_bits_give_just_inverted_and_the_revert() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let geometry = s.geometry_mut(c);
        geometry.inversion_376 = 0b101;
        assert!(!geometry.just_inverted(false));
        assert!(geometry.just_inverted(true));
        geometry.revert_inversion_flag();
        assert_eq!(geometry.inversion_376, 0b001);
        geometry.inversion_376 = 0b010;
        geometry.revert_inversion_flag();
        assert_eq!(geometry.inversion_376, 0b110);
    }

    #[test]
    fn an_offset_alone_sends_only_set_radius() {
        let mut app = TestApp::default();
        app.shapes.insert(2, Shape::Circle([3.0, 0.0], 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.app.take_log();
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(c).slots.slots[0].offset_1 = -0.5;
        let main = s.main;
        s.output_partition(main, false);
        assert_eq!(s.app.take_log(), ["set_radius(2, 1.5)"]);
        // An offset of less than 0.2 times the linear accuracy is zero: no callback.
        s.globals.apply_state = ApplyState(4);
        let offset = 0.1 * s.globals.linear_accuracy;
        s.geometry_mut(c).slots.slots[0].offset_1 = offset;
        s.output_partition(main, false);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_not_changed_conversion_applies_to_the_versions_400_and_410() {
        assert_eq!(convert_not_changed(0, 9), 10);
        assert_eq!(convert_not_changed(1, 1), 10);
        assert_eq!(convert_not_changed(2, 9), 9);
    }
}
