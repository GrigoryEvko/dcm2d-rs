//! The shape change of a regenerated parametric curve of the application (`DCM_PARAMETRIC`, the type 4):
//! `DCM2_g_node_data::apply_shape_change` (0x5dee00, slot 21 of the base node data) and `DCM2_gm_apply_shape_change`
//! (0x5c89d0) of the type 4.
//!
//! A parametric curve with dependence constraints is regenerated: the application makes the curve again from its
//! dependees (`parametric_regenerate`). Then the library reads the discontinuities again, resets the evaluation caches
//! of the curve and of its dependents, reads the cached values of the curve, and gives the locked help parameters
//! their source values again.

use dcm_frustum::app::Application;

use super::System;
use super::compute::NOT_GEOMETRY_BITS;
use super::nodes::{FixedState, GNode};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};

/// The `apply_type` of `DCM2_g_node_data::apply_shape_change` that asks for an undo: `DCM2_gm_apply_shape_change`
/// gets `apply_type == 1` as its second argument.
pub(crate) const APPLY_UNDO: i32 = 1;

/// The type bits of a set geometry (0x4000380): `DCM2_g_node_list::regenerate_parametrics` walks the members of such
/// a node (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;

/// The bit 0x20000 of the g node flag word +488 (the bit 1 of the byte +490). Only `DCM2_copy_g_node::
/// make_copy_base_rigid` (0x31dd10) sets it, on a copy g node.
const COPY_BASE_RIGID: u32 = 0x2_0000;

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::regenerate_all_parametrics()` (0x635f20) of the partition `p`: with a parametric in the
    /// global data (+20), [`Self::regenerate_parametrics`] with the update type 0 of the unknown list (+56), the
    /// resolved list (+72), and the unresolved list (+80). O(n) in the nodes, plus the regenerates.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::regenerate_parametrics`].
    pub fn regenerate_all_parametrics(&mut self, p: Id<super::Partition>) {
        if self.partitions[p].global_data.parametrics == 0 {
            return;
        }
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            self.regenerate_parametrics(list, 0);
        }
    }

    /// `DCM2_g_node_list::regenerate_parametrics(global_data, update_type)` (0x72fc50) of the list `list`. O(n) in the
    /// nodes of the list, plus the regenerates.
    ///
    /// `DCM2_app_frustum_manager(true, globals byte +368)` sets a byte that the port does not keep (refer to
    /// `regenerate_during_compute`). A new `DCM2_auto_reset_flag` of the controller (global data +140) marks the
    /// regenerated nodes, and its destructor removes the flags at the end of the list. Each g node of the list, from
    /// the head, gets slot 297 (`regenerate_parametric`, 0x5f4690) with the update type and the flag.
    ///
    /// # Panics
    ///
    /// A node with the type bits of a set (0x4000380) does not get slot 297: the function runs on its member list
    /// (slot 26) in its place, with a new flag.
    ///
    /// # Panics
    ///
    /// For a node with the type bits of a set and no member list (an internal set node, task B.5), and for the stops
    /// of `regenerate_parametric`.
    pub fn regenerate_parametrics(&mut self, list: Id<NodeList<GNode>>, update_type: i32) {
        let mut flagged = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                let members = self.g_nodes[g].app_set.as_ref().map(|set| set.members);
                let members = members.unwrap_or_else(|| {
                    panic!(
                        "the members of an internal set in DCM2_g_node_list::regenerate_parametrics (0x72fc50) come \
                         with task B.5"
                    )
                });
                self.regenerate_parametrics(members, update_type);
                continue;
            }
            self.regenerate_parametric(g, update_type, &mut flagged);
        }
    }

    /// `DCM2_g_node::regenerate_parametric(update_type, flag)` (slot 297, 0x5f4690) of `g`. The nodes in `flagged`
    /// have the flag. O(n + b) in the reached curves and their bonds.
    ///
    /// 1. A node that is not a regenerated parametric ([`Self::a_regenerated_parametric`] with `false`), a spline or
    ///    a conic (the types 5 and 6), and a node with the flag do not change. Else the node gets the flag.
    /// 2. Without the bit 0x20000 of +488: the type bits 0xA703800, or a node that is not a regenerated parametric,
    ///    stop here. An update type that is not 0 continues only for the update type 2: slot 33 of the geometry
    ///    (`pgm_loop_parametric`) is `false`, because the port has no profile frustum.
    /// 3. `stack_children` (0x607c40) of the original (slot 62) gives the original only. Each active bond of a node
    ///    of the stack (the count +16 of the list +168, from the head) with a d node of the type 15 or 24 whose
    ///    dependent is that node: the offset base (slot 13 of the node data) of the dependee gets this function if
    ///    its type is 4.
    /// 4. Slot 295 is the base `apply_shape_change`, thus slot 21 of the node data with (false, 0, true, false):
    ///    [`Self::apply_shape_change`].
    /// 5. In an apply state other than 0 (global data +256): `zero_transforms(flag, true, true)` with a new flag
    ///    ([`Self::zero_all_transforms`]).
    ///
    /// The dependees come first, thus the curves of a chain of dependences regenerate from the last dependee.
    ///
    /// # Panics
    ///
    /// For a node with split children (the children of `stack_children`, task B.3), and for the stops of the called
    /// functions.
    pub(crate) fn regenerate_parametric(&mut self, g: Id<GNode>, update_type: i32, flagged: &mut Vec<Id<GNode>>) {
        if !self.a_regenerated_parametric(g, false) || matches!(self.geometry(g).kind.0, 5 | 6) {
            return;
        }
        if flagged.contains(&g) {
            return;
        }
        flagged.push(g);
        if self.g_nodes[g].flags & COPY_BASE_RIGID == 0 {
            if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 || !self.a_regenerated_parametric(g, false) {
                return;
            }
            if update_type != 0 && update_type != 2 {
                return;
            }
        }
        let original = self.split_original(g);
        assert!(
            !self.split_nodes.parent.values().any(|&parent| parent == original),
            "stack_children (0x607c40) of a curve with split children in DCM2_g_node::regenerate_parametric \
             (0x5f4690) comes with task B.3"
        );
        for h in self.active_bonds(original) {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if !matches!(node.kind.0, 15 | 24) || self.bonds[node.bonds[0]].g_node != original {
                continue;
            }
            let dependee = self.offset_base(self.other_node(node.bonds[0]));
            if self.geometry(dependee).kind == GeometryKind::PARAMETRIC {
                self.regenerate_parametric(dependee, update_type, flagged);
            }
        }
        let _ = self.apply_shape_change(g, false, 0, true, false);
        if self.globals.apply_state.0 != 0 {
            self.zero_all_transforms(g);
        }
    }

    /// `DCM2_g_node_data::apply_shape_change(a1, apply_type, a3, a4)` (slot 21 of the base node data, 0x5dee00) of
    /// `g`. The result is the result of [`Self::gm_apply_parametric_shape_change`]. O(n) in the dependents and the p
    /// nodes of `g`.
    ///
    /// 1. The dependee solver of the original of `g` (+368) is null: only `initialise_dependee_solvers` (0x727000)
    ///    makes one, and `prepare_for_resolve` (0x64eaf0) calls it only with the manager globals byte +247, which is 0
    ///    in the port. Thus `compute_dependees` and `DCM2_dependee_solver::reset(a1)` do not occur.
    /// 2. Slot 196 of the geometry (`param_cache_reset_cached_values`) resets the evaluation cache.
    /// 3. `DCM2_making_shape_change_callout` (0x987990) acts only for a spline (the type 5).
    /// 4. Slot 177 of the geometry gives the geometry, and [`Self::gm_apply_parametric_shape_change`] with the undo
    ///    flag `apply_type == 1` gives the result.
    /// 5. `reset_param_caches` (0x5de9d0): [`Self::reset_param_caches`] with a new flag of the controller (global data
    ///    +140). Then each node of the stack loses the flag again.
    /// 6. Slot 45 of the offset base (`offset_base`, the g node of the base node data): `update_cache(false, true,
    ///    true, 0)`, which is [`Self::update_g_cache`] with `all` and the options 0. The original of `g` (slot 62), if
    ///    it is not `g`, gets the same refresh.
    /// 7. `gather_offset_tree(stack, true, false)` (0x76aa90) gives `g` only, because `g` has no offset. Without t
    ///    nodes ([`Self::use_t_nodes`]), each fixed p node (+248 is 0) of the p node list (slot 27) of the original of
    ///    `g`, from the head, gets [`Self::update_locked_hp`].
    ///
    /// The original does not read `a3` and `a4`.
    ///
    /// # Panics
    ///
    /// For a geometry with offset curves (the refresh of the offset tree with the first argument `false`, and the
    /// gather of the offset tree), and for t nodes (the slot 376 of each t node of the family tree, task B.2). Also
    /// for the stops of the called functions.
    pub(crate) fn base_apply_shape_change(&mut self, g: Id<GNode>, a1: bool, apply_type: i32) -> bool {
        // The argument of `DCM2_dependee_solver::reset`, which the port does not have (step 1).
        let _ = a1;
        assert!(
            self.g_nodes[g].offsets.is_empty(),
            "DCM2_g_node_data::apply_shape_change (0x5dee00) of a geometry with offset curves (update_cache_for_tree \
             and gather_offset_tree) comes with task CB.P"
        );
        self.param_cache_reset(g);
        let result = self.gm_apply_parametric_shape_change(g, apply_type == APPLY_UNDO);
        self.reset_param_caches(g);
        self.update_g_cache(g, true, 0);
        let original = self.split_original(g);
        if original != g {
            self.update_g_cache(original, true, 0);
        }
        let p = self.idim_sys(g);
        assert!(
            !self.use_t_nodes(p),
            "the t nodes of the family tree in DCM2_g_node_data::apply_shape_change (0x5dee00) come with task B.2"
        );
        if let Some(&list) = self.p_nodes.by_g.get(&original) {
            for q in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
                if self.p_nodes.nodes[q].fixed == FixedState::FIXED {
                    self.update_locked_hp(q);
                }
            }
        }
        result
    }

    /// `DCM2_gm_apply_shape_change(G, undo)` (0x5c89d0) of the parametric curve of `g` (the type 4). O(n) in the
    /// discontinuities.
    ///
    /// Without `undo`: `DCM2_frustum_wrapper::parametric_regenerate` (0x55ede0) sends `parametric_regenerate` with the
    /// application pointer of the curve. Then `flush_discontinuity_map` (0x773130) refreshes the map
    /// (`DCM2_discontinuity_map::refresh`, 0x3c07b0), and the result is `true`.
    ///
    /// With `undo`: `parametric_undo_regenerate` (0x55ef00) gives the result. A result of `false` returns `false`. Else
    /// the map refresh, and the result is `true`.
    ///
    /// The value reads of the geometries with no cache come before the callback in the original, thus the port sends
    /// them first ([`Self::send_frustum_reads`]).
    ///
    /// The port has no profile frustum, thus the paths of `pgm_frustum` and `pgm_controlled_parametric` (the byte +32
    /// bit 1) do not occur.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a parametric curve of the application.
    pub(crate) fn gm_apply_parametric_shape_change(&mut self, g: Id<GNode>, undo: bool) -> bool {
        let geometry = self.geometry(g);
        assert!(
            geometry.kind == GeometryKind::PARAMETRIC && geometry.parametric.is_some(),
            "DCM2_gm_apply_shape_change (0x5c89d0) of the geometry type {} in the base apply_shape_change comes with \
             task B.3",
            geometry.kind.0
        );
        let app = geometry.app;
        self.send_frustum_reads();
        if undo {
            if !self.app.parametric_undo_regenerate(app) {
                return false;
            }
        } else {
            self.app.parametric_regenerate(app);
        }
        self.refresh_discontinuity_map(g);
        true
    }

    /// Slot 196 of the geometry of `g` (`param_cache_reset_cached_values`): the evaluation cache of a parametric
    /// curve (0x76de60) resets. The other geometries (0x774ad0, and 0x5dd6f0 of a spline) have no cache. O(1).
    ///
    /// The slot of a `DCM2_copy_geometry` (0x32ea80) calls the slot of its original geometry. The port makes no copy
    /// of a curve (`add_copy_g` of a curve stops, task B.3).
    pub(crate) fn param_cache_reset(&mut self, g: Id<GNode>) {
        if let Some(curve) = self.geometry_mut(g).parametric.as_deref_mut() {
            curve.cache.get_mut().reset();
        }
    }

    /// `reset_param_caches(g, flag, stack)` (0x5de9d0) of `g`: slot 196 of the geometry of `g` if its type bit has no
    /// bit of 0xA703800, then the flag and the push of `g`. Then the dependent (`DCM2_d_node::dependent`, 0x795270)
    /// of each active bond (the count +16 of the list +168, from the head) with a d node of the type 15, 24, or 66
    /// gets the same function, if it does not have the flag. O(n + b) in the reached nodes and their bonds.
    ///
    /// The caller removes the flags of the stack after the walk. Slot 196 sends no callback, thus only the set of the
    /// reached nodes has an effect.
    pub(crate) fn reset_param_caches(&mut self, g: Id<GNode>) {
        let mut flagged = vec![g];
        let mut todo = vec![g];
        while let Some(n) = todo.pop() {
            if self.geometry(n).type_bit & NOT_GEOMETRY_BITS == 0 {
                self.param_cache_reset(n);
            }
            for h in self.active_bonds(n) {
                let d = self.bonds[h].d_node;
                if !matches!(self.d_nodes[d].kind.0, 15 | 24 | 66) {
                    continue;
                }
                let dependent = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                if !flagged.contains(&dependent) {
                    flagged.push(dependent);
                    todo.push(dependent);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::model::kinds::ConstraintKind;
    use crate::model::parametric::CachedEvaluation;
    use crate::system::parametric::ParametricGeometry;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the point 1 as a parametric curve that depends on the point 2 (a DEPENDENCE with the curve as
    /// the dependent), and a value in the ring of the evaluation cache. Return the system, the curve, and the point.
    fn dependent_curve() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let curve = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let geometry = s.geometry_mut(curve);
        geometry.kind = GeometryKind::PARAMETRIC;
        geometry.parametric = Some(Box::new(ParametricGeometry::new(1.0e-8)));
        let cache = s.parametric_curve_mut(curve).cache.get_mut();
        cache.ring[0] = CachedEvaluation::default();
        cache.count = 1;
        let p = s.partition_of(curve);
        let list = s.partitions[p].system_dimensions;
        let d = s.construct_plain_d_node(curve, point, ConstraintKind::DEPENDENCE, list);
        for g in [curve, point] {
            s.g_nodes[g].bond_counts.0[0] = 1;
        }
        assert_eq!(s.bonds[s.d_nodes[d].bonds[0]].g_node, curve);
        (s, curve, point)
    }

    #[test]
    fn the_reset_reaches_the_dependent_curve_through_a_dependence() {
        let (mut s, curve, point) = dependent_curve();
        s.reset_param_caches(point);
        assert_eq!(s.parametric_curve(curve).cache.borrow().count, 0);
    }

    #[test]
    fn the_reset_does_not_go_from_the_dependent_to_its_dependee() {
        // The walk goes only to the dependent (the first bond) of each dependence. The point has no cache, and the walk
        // stops at the curve.
        let (mut s, curve, point) = dependent_curve();
        s.reset_param_caches(curve);
        assert_eq!(s.parametric_curve(curve).cache.borrow().count, 0);
        s.param_cache_reset(point);
        assert!(s.geometry(point).parametric.is_none());
    }

    #[test]
    #[should_panic(expected = "did not register DCM_parametric_regenerate")]
    fn the_regenerate_of_a_list_asks_the_application_to_make_the_curve_again() {
        // The curve with the DEPENDENCE is a regenerated parametric. The test application has no parametric
        // callbacks, thus the callback of the regenerate stops.
        let (mut s, curve, _) = dependent_curve();
        let p = s.partition_of(curve);
        let unknown = s.partitions[p].unknown;
        s.regenerate_parametrics(unknown, 0);
    }

    #[test]
    fn the_regenerate_of_a_list_skips_the_update_type_1() {
        // The update type 1 needs a curve of a profile loop (slot 33 of the geometry), which the port does not have.
        let (mut s, curve, _) = dependent_curve();
        let p = s.partition_of(curve);
        let unknown = s.partitions[p].unknown;
        s.app.take_log();
        s.regenerate_parametrics(unknown, 1);
        assert!(s.app.take_log().is_empty());
    }
}
