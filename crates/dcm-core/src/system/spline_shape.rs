//! The regenerate of a spline in the compute (task B.3, part l): `DCM2_g_node::regenerate_during_compute` (0x8fd980),
//! `DCM2_spline_g_node_data::apply_shape_change` (0x99b250), and the steps after them.
//!
//! `compute_root` (0x8fe870) of a regenerated parametric with no positioning bond calls `regenerate_during_compute(true,
//! false)`. `gdb` measured the calls of `b3_comsol_spline` and `x2_comsol_spline`. Each call comes from
//! `compute_root`, one time in the jiggled pass (the state 5) and one time in the normal pass (the state 4):
//!
//! - `b3_comsol_spline`: the spline of the control g nodes 1 thru 4. The state 4 writes the control point 2 = (3.5,
//!   2.0) into the curve.
//! - `x2_comsol_spline`: the `CubicBezier` (the dependence CP) takes the same path. The `InterpolationCurve` (the
//!   dependence `INTERP`) takes the path of the interpolation conditions: `new_parameterisation` (0x99b050) and
//!   `solve_interp_conditions` (0x990e80), the decompiled label 59 of `apply_shape_change`.
//!
//! Each measured call gives the result 1, then `zero_transform(false)`, then `update_parametric_help_data(original,
//! null)`.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::compute::NOT_GEOMETRY_BITS;
use super::nodes::{Bond, DNode, FixedState, GNode, VNode};
use super::p_node::PNode;
use super::spline_solver;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::view::ApplyState;

/// The key of option 17703 (`FDCM_OPKEY_STATUSES_MODE`).
const STATUSES_MODE: i32 = 17703;

/// The bit 3 of the p node flag word +184, which `update_locked_hp` (0x8580e0) tests.
const P_NODE_BIT_3: u32 = 8;

/// The bit 0x40000 of the g node flag word +488: `add_transform_substitution` (0x63be40) sets it on the original of a
/// substituted split child. `transform` (0x631560) and `find_substitute` (0x63bfb0) test it (the bit 2 of +490).
pub const TRANSFORM_SUBSTITUTED: u32 = 0x4_0000;

/// Stop at a part of the regenerate of a spline that no scenario reaches.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the regenerate of a spline comes with task B.3 (part l)")
}

/// Return `true` for the geometry types 4, 5, and 6 (the parametric types), which `DCM2_dimension_data::
/// update_parameters` (0x381fb0) tests with `type − 4 ≤ 2` (an unsigned compare). O(1).
const fn parametric_type(kind: GeometryKind) -> bool {
    matches!(kind.0, 4..=6)
}

/// Return `true` for the states of the `update_parameters(true, false)` path of `update_parametric_help_data`
/// (0x8fd7b0): the states 2, 5, 6, 12, and 13 of the table `CSWTCH_180` (the states with the transform slot 2), and
/// the states 7, 8, and 9 (0x8fd891 thru 0x8fd8a6, 0x8fd940 thru 0x8fd951). O(1).
fn jiggled_parameter_state(state: ApplyState) -> bool {
    state.slot() == 2 || (7..=9).contains(&state.0)
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::regenerate_during_compute(a1, a2)` (0x8fd980) of the spline `g`. The result is the result of
    /// [`Self::apply_shape_change`]. O(n) in the control points and the bonds of `g`.
    ///
    /// 1. `DCM2_app_frustum_manager(true, globals byte +368)` sets the byte, and its destructor writes the old value
    ///    again. A search of the disassembly for `byte ptr` operands at +0x170 found no reader of that byte of the
    ///    manager globals (not proven: other operand forms were not searched). Thus the port does not keep it.
    /// 2. Slot 299 (`regen_para_transform_subs`) is the base function, which calls the base function of the node
    ///    data: [`Self::regen_para_transform_subs`].
    /// 3. Slot 295 (`apply_shape_change`) is the base function, which calls slot 21 of the node data:
    ///    [`Self::apply_shape_change`]`(true, 0, a1, a2)`. A result of `false` stops here.
    /// 4. `clear_transform_substitutions` (0x63c030) of the partition of `g`
    ///    ([`Self::clear_transform_substitutions`]). A result of `false` in step 3 keeps the substitutions.
    /// 5. A new `DCM2_flag` of the controller (global data +140) is not on the node (+32), thus the node gets the
    ///    flag, [`Self::zero_transform`] runs, and the node loses the flag again.
    /// 6. With `a1`, and the step count of the partition (+2756) not more than 1: `pgm_loop_parametric` (slot 33 of
    ///    the geometry freedom, slot 177 of the geometry) is the base function, the byte +31 of the manager globals
    ///    is 0 (measured), and the apply state is not 12 or 13. Then [`Self::update_parametric_help_data`] of the
    ///    original (slot 62) of `g`.
    ///
    /// Only `compute_in_steps_inner` (0x64c450) writes a step count that is not 0 ([`super::Partition::step_count`]).
    /// The count stays after the compute in steps, thus the computes of the steps 2 and more, and the computes after
    /// them, do not refresh the help parameters.
    ///
    /// `gdb` measured the generated CAD model of the seed 11651: the calls from `compute_root` in the states 4 and 2
    /// call `update_parametric_help_data`, and the calls in the state 12 do not. `gdb` measured the CAD model 336
    /// (the step 70, a cubic spline with a help parameter in the state 4): the computes of the step counts 0 and 1
    /// call `update_parametric_help_data`, and the computes of the counts 2 thru 5 do not.
    ///
    /// # Panics
    ///
    /// For the stops of the called functions. Slot 21 of the node data of a conic is
    /// `DCM2_conic_g_node_data::apply_shape_change` (0x3094a0, `System::conic_apply_shape_change`).
    pub(crate) fn regenerate_during_compute(&mut self, g: Id<GNode>, a1: bool, a2: bool) -> bool {
        self.regen_para_transform_subs(g);
        if !self.apply_shape_change(g, true, 0, a1, a2) {
            return false;
        }
        let p = self.idim_sys(g);
        self.clear_transform_substitutions(p);
        self.zero_transform(g);
        if a1 && self.partitions[p].step_count <= 1 && !matches!(self.globals.apply_state.0, 12 | 13) {
            let original = self.split_original(g);
            self.update_parametric_help_data(original);
        }
        true
    }

    /// `DCM2_g_node_data::regen_para_transform_subs()` (0x8fc850, inline in 0x8fd980): each bond of `g` (the list
    /// +168, all its bonds) with a d node of the type 15 or 24 gives [`Self::add_transform_substitution`] of the g
    /// node of its other bond on the partition of `g` (slot 28). O(b) in the bonds of `g`.
    ///
    /// `gdb` measured four calls in each regenerate of `b3_comsol_spline` (the four control points, the type 15),
    /// each with no substitution.
    pub(crate) fn regen_para_transform_subs(&mut self, g: Id<GNode>) {
        let p = self.idim_sys(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            if kind != 24 && kind != 15 {
                continue;
            }
            let partner = self.partner(h);
            self.add_transform_substitution(p, partner);
        }
    }

    /// Slot 28 of the g node `g` (`idim_sys`, 0x5e0010): the partition of the global data of the node (+56). O(1).
    ///
    /// A node of a partition list gives the owner of the list ([`Self::partition_of`]). A node in no such list (a
    /// node of a subdiagram decomposition or a split child, which the solve of one partition makes) gives the
    /// partition of the active g2 globals, which is the partition of the solve.
    pub(crate) fn idim_sys(&self, g: Id<GNode>) -> Id<super::Partition> {
        self.g_nodes[g]
            .links
            .list_field()
            .and_then(|list| self.owner.get(&list).copied())
            .unwrap_or(self.g2_owner)
    }

    /// `DCM2_idimension_system::add_transform_substitution(n)` (0x63be40) on the partition `p`. O(1).
    ///
    /// The function acts only if the original of `n` (slot 62, [`Self::split_original`]) is not `n`, that is for a
    /// split child. Then the original gets the bit 0x40000 of +488, and `n` goes to the top of the substitution stack
    /// (+2408). The first push makes the stack (0x420 bytes).
    ///
    /// The transform enquiry of the original (`DCM2_idimension_system::transform`, 0x631560) then gives the
    /// transform of `n` ([`Self::find_substitute`]).
    pub fn add_transform_substitution(&mut self, p: Id<super::Partition>, n: Id<GNode>) {
        let original = self.split_original(n);
        if original == n {
            return;
        }
        self.g_nodes[original].flags |= TRANSFORM_SUBSTITUTED;
        self.partitions[p].transform_substitutions.insert(0, n);
    }

    /// `DCM2_idimension_system::clear_transform_substitutions()` (0x63c030) on the partition `p`: each node of the
    /// stack loses the bit 0x40000 of +488, and the stack goes. O(k) in the substitutions.
    ///
    /// The original pushes the split child and sets the bit on its original. Thus the bit of the original stays.
    pub fn clear_transform_substitutions(&mut self, p: Id<super::Partition>) {
        for n in std::mem::take(&mut self.partitions[p].transform_substitutions) {
            self.g_nodes[n].flags &= !TRANSFORM_SUBSTITUTED;
        }
    }

    /// `DCM2_idimension_system::find_substitute(g)` (0x63bfb0) and the inline copy at the start of
    /// `DCM2_idimension_system::transform` (0x631560) on the partition `p`: the first node of the substitution
    /// stack, from the top, whose original (slot 62) is `g`, if `g` has the bit 0x40000 of +488. Else `g`. O(k) in
    /// the substitutions.
    #[must_use]
    pub fn find_substitute(&self, p: Id<super::Partition>, g: Id<GNode>) -> Id<GNode> {
        if self.g_nodes[g].flags & TRANSFORM_SUBSTITUTED == 0 {
            return g;
        }
        self.partitions[p]
            .transform_substitutions
            .iter()
            .copied()
            .find(|&n| self.split_original(n) == g)
            .unwrap_or(g)
    }

    /// Slot 21 of the node data of `g`, `apply_shape_change(a1, apply_type, a3, a4)`: the function of the spline node
    /// data ([`Self::spline_apply_shape_change`]), of the conic node data ([`Self::conic_apply_shape_change`] with
    /// `a3`), or of the base node data ([`Self::base_apply_shape_change`], for a parametric curve of the application).
    /// O(n) in the control points, the dependents, and the p nodes of `g`.
    ///
    /// # Panics
    ///
    /// For the stops of the three functions.
    pub(crate) fn apply_shape_change(&mut self, g: Id<GNode>, a1: bool, apply_type: i32, a3: bool, a4: bool) -> bool {
        let geometry = self.geometry(g);
        if geometry.spline.is_some() {
            self.spline_apply_shape_change(g, a1, apply_type, a3, a4)
        } else if geometry.kind == GeometryKind::CONIC {
            self.conic_apply_shape_change(g, a3)
        } else {
            self.base_apply_shape_change(g, a1, apply_type)
        }
    }

    /// `DCM2_spline_g_node_data::apply_shape_change(a1, apply_type, a3, a4)` (slot 21 of the node data, 0x99b250) of
    /// the spline `g`. O(n) in the control points and the p nodes of `g`.
    ///
    /// 1. Slot 18 (`should_be_regenerated`) and slot 24 (`rigid`) are the base functions. A `RIGID` spline (+36 is
    ///    0), a fixed g node (+140 is 0), `fixed_offsets`, and `relative_has_dependees` give `true` with no other
    ///    step.
    /// 2. `my_set(false)` (refer to [`Self::my_set`]) gives no set in the port, thus the transform path of a spline in
    ///    a set does not occur.
    /// 3. Slot 52 (`an_interp_dependent_spline`) is the base function: the dependence `INTERP` (+40 is 1) takes the
    ///    path of the interpolation conditions (the decompiled label 59, [`Self::interp_shape_change`]). Its result
    ///    `false` is the result.
    /// 4. Else, each control point (slot 33, [`Self::control_point`]) that is not null gives its position: slot 169
    ///    (`DCM2_point::value(true)`, 0x5b7a20) is the cached point with the transform of the apply state
    ///    ([`Self::transformed_position`]). [`Self::spline_update_control_point`] (slot 145) writes it into the curve.
    /// 5. Slot 45 of `g` (`update_cache(false, true, true, 0)`): [`Self::update_g_cache_tree`] with `all` and the
    ///    options 0. The first argument `false` gives the offsets and copies of `g` slot 200 of their geometry, not a
    ///    read. The original of `g` (slot 62) is `g`.
    /// 6. With `a3`: `gather_offset_tree(stack, true, false)` (0x76aa90) gives `g` and its offsets (a fixed p node of
    ///    an offset is a named stop: the sequence of the tree has no port). Each fixed p node (+248 is 0) of the p node list of `g` (slot 216, +184), from the head, gets
    ///    [`Self::update_locked_hp`]. The p node +160 is null: no function of the port makes such a p node.
    ///
    /// The result is `true`, or `false` from the step 3. The original does not read the arguments `a1` and
    /// `apply_type`: the first instructions write `rdx` (0x99b28f) and `esi` (0x99b312) before a read. Only a call of
    /// slot 18 or 24 that is not the function of the spline node data (`should_be_regenerated`, 0x989750, and `rigid`,
    /// 0x2951c0) gets `rsi`, and each function of these two slots (also 0x5de420 and 0x5de490 of the base node data)
    /// takes no argument. `a4` is read only in the path of the interpolation conditions.
    ///
    /// `gdb` measured the step 4 in `b3_comsol_spline`: slot 169 is `DCM2_point::value(bool)`, and the state 4 of
    /// the first `re_evaluate` writes (0, 0), (1, 2), (0x400c000000000000, 0x4000000000000000), and (4, 0). The
    /// jiggled pass (the state 5) writes the jiggled points, for example (0x3ff002fa235954b8, 0x40000324a710d941).
    /// Then two fixed p nodes get `update_locked_hp`.
    ///
    /// # Panics
    ///
    /// For the path that no scenario reaches: a spline in a set. Also for the stops of the called functions.
    fn spline_apply_shape_change(&mut self, g: Id<GNode>, a1: bool, apply_type: i32, a3: bool, a4: bool) -> bool {
        // The two arguments that the original does not read.
        let _ = (a1, apply_type);
        if self.spline(g).rigidity == 0 || self.g_nodes[g].fixed == FixedState::FIXED {
            return true;
        }
        if self.relative_has_dependees(g) {
            return true;
        }
        if self.my_set(g).is_some() {
            not_ported(
                "the transform path of a spline in a set in apply_shape_change",
                0x99_b5f9,
            );
        }
        if self.spline(g).dependence == 1 {
            if !self.interp_shape_change(g, a4) {
                return false;
            }
        } else {
            let n = self.spline(g).control_nodes.len();
            for i in 0..n {
                let Some(cp) = self.control_point(g, i) else {
                    continue;
                };
                // Slot 169 (`value(true)`) of the control point, also of an internal point of `process_spline`.
                let [x, y] = self.control_point_position(cp);
                let p = self.transformed_position(cp, Vec2::new(x, y));
                self.spline_update_control_point(g, i, [p.x, p.y]);
            }
        }
        // `update_cache(false, true, true, 0)`: the offsets of the spline do not read the application.
        self.update_g_cache_tree(g, false, true, 0);
        if !a3 {
            return true;
        }
        for o in self.offset_tree(g) {
            assert!(
                self.p_nodes.by_g.get(&o).is_none_or(|&list| {
                    nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list)
                        .into_iter()
                        .all(|p| self.p_nodes.nodes[p].fixed != FixedState::FIXED)
                }),
                "update_locked_hp of a fixed p node of an offset of a spline in apply_shape_change (0x99b250, the \
                 sequence of gather_offset_tree) comes with task C.1ot"
            );
        }
        if let Some(&list) = self.p_nodes.by_g.get(&g) {
            for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
                if self.p_nodes.nodes[p].fixed == FixedState::FIXED {
                    self.update_locked_hp(p);
                }
            }
        }
        true
    }

    /// `relative_has_dependees(g)` (0x988c30): `true` if a node of `stack_children` of the original of `g` (slot 62,
    /// [`Self::stack_children`], from the top) that is not `g` is a regenerated parametric
    /// (`a_regenerated_parametric(false)`). O(n) in the split family of the original.
    pub(super) fn relative_has_dependees(&self, g: Id<GNode>) -> bool {
        self.stack_children(self.split_original(g))
            .into_iter()
            .rev()
            .any(|x| x != g && self.a_regenerated_parametric(x, false))
    }

    /// The path of the interpolation conditions in `apply_shape_change` (0x99b250, the decompiled label 59) of the
    /// spline `g` with the argument `a4`. Return `false` if `apply_shape_change` returns `false`. O(s m n²), refer to
    /// [`Self::solve_interp_shape`].
    ///
    /// 1. [`Self::new_parameterisation`]: its result `false` returns `false`.
    /// 2. With `a4` and a fast spline solver (+384): [`Self::fast_spline_solve`] (0x9ac5f0). The result 4 returns
    ///    `false`, and each other result `true`.
    /// 3. Else [`Self::solve_interp_shape`] with `linear` = `a4`. The result `NOT_SOLVED` (4) returns `false` with no
    ///    write. Else slot 145 ([`Self::spline_update_control_point`]) writes each solved control point into the curve.
    ///
    /// `gdb` measured each call of `x2_comsol_spline` (the states 5 and 4) and the calls of the first two
    /// `re_evaluate` calls of the CAD model of the seed 14025 (the states 4 and 12): `a4` is false and the spline has
    /// a fast solver. Each measured solve gives 0. The state 5 of `x2_comsol_spline` writes (0x3fb9b809e9c70b8a, 0xbfb9490c46496456),
    /// (0x3fdf28d519647f28, 0x3ffa3f5a4c654b99), (0x3ffe1d98b8a1231c, 0xbfe30491a2fedbd3), and (0x40033494fa1c4fa1,
    /// 0x3ff0038338ae8cd0). The state 4 then writes (0x3fdf1ce063d954c1, 0x3ffa3aa5a311c8a4) as the second point: the
    /// add gave 0x3fdf1ce063d954be from different first points.
    ///
    /// # Panics
    ///
    /// For the stops of the called functions.
    fn interp_shape_change(&mut self, g: Id<GNode>, a4: bool) -> bool {
        if !self.new_parameterisation(g) {
            return false;
        }
        if a4 && self.spline(g).fast_solver.is_some() {
            return self.fast_spline_solve(g) != super::spline_fast::FAST_NOT_SOLVED;
        }
        let (result, points) = self.solve_interp_shape(g, a4);
        if result == spline_solver::NOT_SOLVED {
            return false;
        }
        for (i, p) in points.into_iter().enumerate() {
            self.spline_update_control_point(g, i, p);
        }
        true
    }

    /// `DCM2_p_node::update_locked_hp()` (0x8580e0) of the p node `p`. O(1).
    ///
    /// 1. Without the bit 3 of +184 and with no p node at +152 (no function of the port makes one), a parametric end
    ///    (+216) that is not 0 writes a limit of the geometry into the help point of the source (the dimension data
    ///    +136).
    /// 2. If `single_geometry` (slot 6 of the dimension data) gives 1, slot 20 (`reset_all_locked_help`). Else slot
    ///    21, `DCM2_dimension_data::reset_locked_help(active_end)` (0x37ff90): [`Self::reset_locked_help_end`] on the
    ///    end 0 if the bond of `p` is the first bond of its d node (`DCM2_h_node::active_end`, 0x61dc60), else on the
    ///    end 1.
    /// 3. Slot 207 (`normal_constraint`, 0x287620) gives 0: the port has no `DCM2_normal_d_node`.
    ///
    /// `gdb` measured each call of `b3_comsol_spline`: +184 is 0x10, +152 is null, +216 is 0, slot 6 is
    /// `single_geometry` with the result 0, slot 21 is `reset_locked_help(true)`, and slot 207 gives 0.
    ///
    /// # Panics
    ///
    /// For a parametric end that is not 0 with no bit 3 (step 1, no scenario reaches it), and for the stops of
    /// [`Self::reset_locked_help_end`].
    pub(crate) fn update_locked_hp(&mut self, p: Id<PNode>) {
        let node = &self.p_nodes.nodes[p];
        if node.flags & P_NODE_BIT_3 == 0 && node.parametric_end != 0 {
            not_ported(
                "update_locked_hp of a parametric end (the help point of the source, +136)",
                0x85_82c8,
            );
        }
        let h: Id<Bond> = node.bond;
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].data.single_geometry {
            // Slot 20 (`reset_all_locked_help`, 0x3833f0) of the single geometry data.
            self.reset_all_locked_help(VNode::D(d));
            return;
        }
        let end = usize::from(self.d_nodes[d].bonds[0] != h);
        self.reset_locked_help_end(VNode::D(d), end);
    }

    /// `DCM2_geometry::zero_transform(false)` (0x5b5620) of the geometry of `g`. O(1).
    ///
    /// The state 0 changes nothing. Each other state sets the slot S(state) ([`ApplyState::slot`], the same map) to the
    /// identity (`set_identity`, which keeps the kind of the scale). The state 4 also sets the rigid concatenation
    /// (+336) and its copy (+344) to the identity, if they exist. For the types 8 and 9, each transform becomes the
    /// directed identity of the scale direction ([`Self::zero_one_transform`]).
    pub(crate) fn zero_transform(&mut self, g: Id<GNode>) {
        let state = self.globals.apply_state;
        if state.0 == 0 {
            return;
        }
        let slot = state.slot();
        self.zero_one_transform(g, |slots| Some(&mut slots.slots[slot]));
        if state.0 == 4 {
            self.zero_one_transform(g, |slots| slots.rigid.as_mut());
            self.zero_one_transform(g, |slots| slots.rigid_copy.as_mut());
        }
    }

    /// `DCM2_g_node::update_parametric_help_data(null)` (0x8fd7b0) of `g`. O(b) in the bonds of `g`.
    ///
    /// Each bond of `g` (the list +168), in the sequence of the list, with a d node that has a help point
    /// (`n_help_points`, 0x386750: an end with a help object):
    ///
    /// 1. With the byte "use best code" (manager globals +19) or option 17703: slot 201 of the d node with the bond, if
    ///    the bond has no t node (+80): refer to [`Self::d_update_parametric_help_data`].
    /// 2. Else, in the states 2, 5, 6, 7, 8, 9, 12, and 13: [`Self::dimension_update_parameters`]`(true, false)`, then
    ///    [`Self::restrict_help_point_to_limits`] with `true` and with `false`.
    /// 3. Else: [`Self::dimension_update_parameters`]`(true, true)`.
    ///
    /// Then the same function on each child (`DCM2_g_node::child`, the split children).
    ///
    /// `gdb` measured `b3_comsol_spline`: the bonds of the spline are four bonds of the type 15, then a type 46 and a
    /// type 6 two times. Only the two COINCIDENT d nodes (6) have a help point. The state 5 calls
    /// `update_parameters(true, false)` and the two restrictions, and the state 4 calls `update_parameters(true,
    /// true)`.
    ///
    /// # Panics
    ///
    /// For the stops of the called functions. O(b·n) in the bonds of `g` and of its n split descendants.
    pub(crate) fn update_parametric_help_data(&mut self, g: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if self.n_help_points(d) == 0 {
                continue;
            }
            if self.globals.use_best_code || self.globals.options.flag(STATUSES_MODE) {
                self.d_update_parametric_help_data(d, h);
                continue;
            }
            let v = VNode::D(d);
            if jiggled_parameter_state(self.globals.apply_state) {
                self.dimension_update_parameters(v, true, false);
                self.restrict_help_point_to_limits(d, true);
                self.restrict_help_point_to_limits(d, false);
            } else {
                self.dimension_update_parameters(v, true, true);
            }
        }
        // The tail of 0x8fd7b0: each split child (`child(k)` from the index 0) gets the same function.
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            self.update_parametric_help_data(child);
        }
    }

    /// `DCM2_d_node::update_parametric_help_data(h)` (slot 201, 0x4021c0) of the d node `d` with its bond `h`. O(1).
    ///
    /// An angle (slot 105, [`Self::d_an_angle`]) does nothing. Else the end of `h` (the end 0 for the first bond +120,
    /// else the end 1) with a help object gets `DCM2_dim_end::update_my_hp_cache(true)` (0x389af0): with no bit 3 of
    /// +36 and a help object that is not locked (+28 and +32 are not 1), slot 1 of the dimension data
    /// ([`Self::update_hp_cache`]) with `true`.
    ///
    /// `gdb` measured the generated CAD model of the seed 11651 (the clamped spline of four control g nodes, the state
    /// 4 of the `evaluate` and of the `re_evaluate`): the two implied COINCIDENT nodes of the spline, each with the
    /// bond of the end 0, and a locked help parameter (+28 is 1). Thus `update_my_hp_cache` makes no call.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::update_hp_cache`].
    pub(crate) fn d_update_parametric_help_data(&mut self, d: Id<DNode>, h: Id<Bond>) {
        if self.d_nodes[d].kind.0 == 25 {
            // Slot 201 of a curve length d node (0x2f40f0): the end of `h` (end 0 for the first bond) with a help
            // object gets `update_my_hp_cache(true)`, with no angle test and no normal support.
            let i = usize::from(self.d_nodes[d].bonds[0] != h);
            if let Some(end) = self.data(VNode::D(d)).parameters[i]
                && end.mask & 8 == 0
                && !end.help.locked()
            {
                self.update_hp_cache(VNode::D(d), i, true);
            }
            return;
        }
        if self.d_an_angle(d) {
            return;
        }
        let i = usize::from(self.d_nodes[d].bonds[0] != h);
        if let Some(normal) = self.normal_of_support(d) {
            self.support_update_parametric_help_data(d, normal, h, i);
            return;
        }
        let v = VNode::D(d);
        let data = self.data(v);
        let (mask, locked) = match (data.parameters[i], &data.vectors[i]) {
            (Some(end), _) => (end.mask, end.help.locked()),
            (None, Some(end)) => (end.mask, end.locked()),
            (None, None) => return,
        };
        if mask & 8 == 0 && !locked {
            self.update_hp_cache(v, i, true);
        }
    }

    /// `DCM2_normal_support_d_node::update_parametric_help_data(h)` (slot 201, 0x402320) of the support d node `d` of
    /// the normal d node `normal`, with the end `i` of the bond `h`. O(1).
    ///
    /// 1. If the end `i` of `d` has a help object: the end j of `normal` is the end 0 if slot 62 (the original,
    ///    [`Self::split_original`]) of the first geometry of `normal` is the original of the geometry of `h`, else the
    ///    end 1. That end gets `DCM2_dim_end::update_my_hp_cache(true)` (0x389af0): with a help object, no bit 3 of
    ///    +36, and a help object that is not locked (+28 and +32 are not 1), slot 1 of the dimension data
    ///    ([`Self::update_hp_cache`]) with `true`.
    /// 2. If the help object of the end `i` is not locked: `DCM2_dim_end::set_help_point` (0x389850) with the help
    ///    point of the end j. For a help parameter, slot 28 of the help object is `set_value(help_point)`
    ///    (0x61aac0): `set_value` with slot 4 (`parameter(true)`) of the help parameter of the end j (measured with
    ///    `gdb` in `wide_17714_30`).
    ///
    /// `gdb` measured `wide_17714_30` (a NORMAL of a line and an ellipse, and an EQUAL_DIRECTION on the ellipse): in
    /// `update_parametric_help_data` of the regenerate of the ellipse, each of the two support d nodes on the ellipse
    /// calls `dimension_parameter` of the NORMAL.
    ///
    /// # Panics
    ///
    /// For step 2 with a help vector (task B.4), and for the stops of [`Self::update_hp_cache`].
    fn support_update_parametric_help_data(&mut self, d: Id<DNode>, normal: Id<DNode>, h: Id<Bond>, i: usize) {
        let data = self.data(VNode::D(d));
        let support_locked = match (data.parameters[i], &data.vectors[i]) {
            (Some(end), _) => end.help.locked(),
            (None, Some(end)) => end.locked(),
            (None, None) => return,
        };
        let first = self.bonds[self.d_nodes[normal].bonds[0]].g_node;
        let j = usize::from(self.split_original(first) != self.split_original(self.bonds[h].g_node));
        let v = VNode::D(normal);
        let data = self.data(v);
        let normal_end = match (data.parameters[j], &data.vectors[j]) {
            (Some(end), _) => Some((end.mask, end.help.locked())),
            (None, Some(end)) => Some((end.mask, end.locked())),
            (None, None) => None,
        };
        if let Some((mask, locked)) = normal_end
            && mask & 8 == 0
            && !locked
        {
            self.update_hp_cache(v, j, true);
        }
        if support_locked {
            return;
        }
        let state = self.globals.apply_state;
        let t = match (self.data(v).parameters[j], self.data(VNode::D(d)).parameters[i]) {
            (Some(end), Some(_)) => end.help.parameter(state, true),
            _ => panic!(
                "DCM2_dim_end::set_help_point (0x389850) of a help vector of a normal support d node comes with task \
                 B.4"
            ),
        };
        if let Some(end) = self.data_mut(VNode::D(d)).parameters[i].as_mut() {
            end.help.set_value(state, t);
        }
    }

    /// `DCM2_dimension_data::n_help_points()` (0x386750) of the d node `d`: the number of ends (+32, +40) with a help
    /// object (+24). O(1).
    ///
    /// # Panics
    ///
    /// For a help point bit with no help parameter and no help vector (the dimension data of `new_dd_from_hps`, task
    /// G.7).
    #[must_use]
    pub(crate) fn n_help_points(&self, d: Id<DNode>) -> u32 {
        let data = &self.d_nodes[d].data;
        (0..2)
            .map(|i| {
                let help = data.parameters[i].is_some() || data.vectors[i].is_some();
                assert!(
                    help || !data.help_points[i],
                    "n_help_points (0x386750) of a help point bit with no help object comes with task G.7"
                );
                u32::from(help)
            })
            .sum()
    }

    /// `DCM2_dimension_data::update_parameters(a1, a2)` (slot 18, 0x381fb0) of `v`. O(1).
    ///
    /// With `a1`, only an end on a geometry of the types 4 thru 6 gets `DCM2_dim_end::update_parameters(a2)`
    /// (0x389aa0). Without `a1`, the two ends get it. The end 0 comes first. `DCM2_dim_end::update_parameters` calls
    /// [`Self::update_hp_cache`]`(a2)` for an end with a help object, no bit 3 of +36, and, with `a2`, a help object
    /// that is not locked. A single geometry data has its own slot ([`Self::single_update_parameters`]).
    ///
    /// # Panics
    ///
    /// For an r node, and for the stops of [`Self::update_hp_cache`].
    pub(crate) fn dimension_update_parameters(&mut self, v: VNode, a1: bool, a2: bool) {
        let VNode::D(d) = v else {
            not_ported("DCM2_dimension_data::update_parameters of an r node", 0x38_1fb0);
        };
        if self.d_nodes[d].data.single_geometry {
            self.single_update_parameters(d, a1, a2);
            return;
        }
        for i in 0..2 {
            let g = self.bonds[self.d_nodes[d].bonds[i]].g_node;
            if a1 && !parametric_type(self.geometry(g).kind) {
                continue;
            }
            let data = self.data(v);
            let (mask, locked) = match (data.parameters[i], &data.vectors[i]) {
                (Some(end), _) => (end.mask, end.help.locked()),
                (None, Some(end)) => (end.mask, end.locked()),
                (None, None) => continue,
            };
            if mask & 8 != 0 || (a2 && locked) {
                continue;
            }
            self.update_hp_cache(v, i, a2);
        }
    }

    /// `restrict_help_point_to_limits(d, a2)` (0x8fc8e0): the end 0 (`a2`) or the end 1 of `d`, on a geometry with no
    /// bit of 0xA703800, with a help parameter (slot 17, `help_parameter`, gives the object), gets `set_value(state,
    /// map_to_parametric_limits(parameter(true)))` (the slots 4, 15, and 30). An end with no help object changes
    /// nothing. O(1).
    ///
    /// `gdb` measured `b3_comsol_spline`: the end 0 of each implied COINCIDENT gives t = 0.0 or 1.0, with the same
    /// mapped value. The end 1 (the point) has no help object.
    ///
    /// # Panics
    ///
    /// For a help vector (no scenario reaches it), and for an offset curve (the slot 66 of `spline_limits`).
    pub(crate) fn restrict_help_point_to_limits(&mut self, d: Id<DNode>, a2: bool) {
        let i = usize::from(!a2);
        let g = self.bonds[self.d_nodes[d].bonds[i]].g_node;
        if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 {
            return;
        }
        let data = &self.d_nodes[d].data;
        if data.vectors[i].is_some() {
            not_ported("restrict_help_point_to_limits of a help vector", 0x8f_c92f);
        }
        if data.parameters[i].is_none() {
            return;
        }
        // Slot 66 (`parametric_limits`) of the geometry: the limits of a spline, 2π and 0 of an ellipse, and the cached
        // limits of a conic or a parametric curve of the application (no callback).
        let limits = if self.geometry(g).kind == GeometryKind::SPLINE {
            self.spline(g).limits
        } else {
            super::normal_help::curve_limits(&self.bond_geometry(g))
        };
        let tol = self.globals.resolutions.relative;
        let state = self.globals.apply_state;
        let Some(end) = self.d_nodes[d].data.parameters[i].as_mut() else {
            unreachable!("the end has a help parameter")
        };
        let t = end.help.parameter(state, true);
        let mapped = end.help.map_to_parametric_limits(t, limits, tol);
        end.help.set_value(state, mapped);
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::model::kinds::ConstraintKind;
    use crate::model::transform::Transform2d;
    use crate::system::spline::SplineInput;
    use crate::system::spline::bits::{CP_G_NODES, KNOT_VECTOR};
    use crate::system::test_app::{Shape, TestApp};

    /// The cubic knots of `b3_comsol_spline`: the two ends are clamped.
    const CLAMPED: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];

    /// The model of `b3_comsol_spline`, with the spline in its partition. Return the system, the spline, and the four
    /// points.
    pub(crate) fn comsol() -> (System<TestApp>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]].iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        s.fix(points[0]);
        s.fix(points[3]);
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 3,
            cp_n: 4,
            knots: &CLAMPED,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        assert!(s.partition());
        s.app.take_log();
        (s, g, points)
    }

    /// A translation by (dx, dy).
    pub(crate) fn translation(dx: f64, dy: f64) -> Transform2d {
        let mut t = Transform2d::IDENTITY;
        t.tx = dx;
        t.ty = dy;
        t
    }

    #[test]
    fn the_shape_change_writes_the_moved_control_point_into_the_curve_and_zeroes_the_transform() {
        let (mut s, g, points) = comsol();
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[2]).slots.slots[0] = translation(0.5, 0.0);
        s.geometry_mut(g).slots.slots[0] = translation(9.0, 9.0);
        assert!(s.regenerate_during_compute(g, true, false));
        let curve = &s.spline(g).curve.points;
        assert_eq!(curve[2], [3.5, 2.0, 1.0]);
        assert_eq!(curve[1], [1.0, 2.0, 1.0]);
        assert_eq!(s.geometry(g).slots.slots[0], Transform2d::IDENTITY);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_state_0_reads_the_cached_point_and_keeps_the_transform() {
        let (mut s, g, points) = comsol();
        s.globals.apply_state = ApplyState(0);
        s.geometry_mut(points[1]).slots.slots[0] = translation(0.5, 0.0);
        s.geometry_mut(g).slots.slots[0] = translation(9.0, 9.0);
        assert!(s.regenerate_during_compute(g, true, false));
        assert_eq!(s.spline(g).curve.points[1], [1.0, 2.0, 1.0]);
        assert_eq!(s.geometry(g).slots.slots[0], translation(9.0, 9.0));
    }

    #[test]
    fn the_shape_change_of_a_fixed_spline_gives_true_and_writes_no_control_point() {
        let (mut s, g, points) = comsol();
        s.fix(g);
        s.app.take_log();
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(points[2]).slots.slots[0] = translation(0.5, 0.0);
        assert!(s.apply_shape_change(g, true, 0, true, false));
        assert_eq!(s.spline(g).curve.points[2], [3.0, 2.0, 1.0]);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn zero_transform_sets_the_slot_of_the_state_and_the_rigid_concatenation_to_the_identity() {
        let (mut s, g, _) = comsol();
        s.globals.apply_state = ApplyState(5);
        s.geometry_mut(g).slots.slots[2] = translation(1.0, 2.0);
        s.geometry_mut(g).slots.slots[0] = translation(3.0, 4.0);
        s.zero_transform(g);
        assert_eq!(s.geometry(g).slots.slots[2], Transform2d::IDENTITY);
        assert_eq!(s.geometry(g).slots.slots[0], translation(3.0, 4.0));
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(g).slots.rigid = Some(translation(5.0, 6.0));
        s.zero_transform(g);
        assert_eq!(s.geometry(g).slots.slots[0], Transform2d::IDENTITY);
        assert_eq!(s.geometry(g).slots.rigid, Some(Transform2d::IDENTITY));
        assert_eq!(s.geometry(g).slots.rigid_copy, None);
    }

    #[test]
    fn the_jiggled_parameter_states_are_the_states_of_the_slot_2_and_7_thru_9() {
        let states: Vec<i32> = (-1..16).filter(|&k| jiggled_parameter_state(ApplyState(k))).collect();
        assert_eq!(states, [2, 5, 6, 7, 8, 9, 12, 13]);
    }

    /// The spline of [`comsol`] with a COINCIDENT of the point 1 at the start, with a fixed help parameter t. Return
    /// the system, the spline, and the d node.
    fn coincident(t: f64) -> (System<TestApp>, Id<GNode>, Id<DNode>) {
        let (mut s, g, points) = comsol();
        let p = s.partition_of(g);
        let list = s.partitions[p].system_dimensions;
        let node = s.construct_plain_d_node(g, points[0], ConstraintKind::COINCIDENT, list);
        s.just_constructed(node);
        let limits = s.spline(g).limits;
        let mut end = crate::model::help_parameter::ParameterEnd::new(false);
        end.help.new_parameter(t, limits, s.globals.resolutions.relative);
        s.d_nodes[node].data.parameters[0] = Some(end);
        (s, g, node)
    }

    #[test]
    fn the_restriction_maps_the_parameter_into_the_limits_of_the_spline() {
        let (mut s, _, d) = coincident(0.5);
        s.globals.apply_state = ApplyState(5);
        let state = s.globals.apply_state;
        let end = s.d_nodes[d].data.parameters[0].as_mut().expect("a help parameter");
        end.help.set_value(state, 1.5);
        s.restrict_help_point_to_limits(d, true);
        s.restrict_help_point_to_limits(d, false);
        let end = s.d_nodes[d].data.parameters[0].expect("a help parameter");
        assert_eq!(end.help.parameter(state, true), 1.0);
        assert_eq!(s.n_help_points(d), 1);
    }

    /// The result of [`processed`]: the system, the spline, the points, and the COINCIDENT nodes.
    pub(crate) type Processed = (System<TestApp>, Id<GNode>, Vec<Id<GNode>>, Vec<Id<DNode>>);

    /// The model of [`comsol`] after `process_spline_g_nodes`: the four DEPENDENCE bonds and the two implied
    /// COINCIDENT nodes of the clamped ends, each with a fixed p node and a locked help parameter with a source.
    /// Return the system, the spline, the points, and the two COINCIDENT nodes.
    pub(crate) fn processed() -> Processed {
        let (mut s, g, points) = comsol();
        // The COMSOL profile writes 0 into option 17703.
        let _ = s.globals.options.set_key(STATUSES_MODE, 0, || false);
        let p = s.partition_of(g);
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.process_spline_g_nodes(p));
        let list = s.partitions[p].system_dimensions;
        let coincidents: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .filter(|&d| s.d_nodes[d].kind == ConstraintKind::COINCIDENT)
            .collect();
        assert_eq!(coincidents.len(), 2);
        s.app.take_log();
        (s, g, points, coincidents)
    }

    #[test]
    fn the_locked_help_parameters_of_the_fixed_p_nodes_get_their_source_again() {
        let (mut s, g, _, coincidents) = processed();
        for &d in &coincidents {
            let end = s.d_nodes[d].data.parameters[0]
                .as_mut()
                .expect("a help parameter on the spline");
            assert!(end.help.locked());
            end.help.base = 0.5;
        }
        assert!(s.apply_shape_change(g, true, 0, true, false));
        let mut bases: Vec<u64> = coincidents
            .iter()
            .map(|&d| {
                let end = s.d_nodes[d].data.parameters[0].expect("a help parameter on the spline");
                assert_eq!(end.mask & 1, 1);
                end.help.base.to_bits()
            })
            .collect();
        bases.sort_unstable();
        assert_eq!(bases, [0.0_f64.to_bits(), 1.0_f64.to_bits()]);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_help_data_of_the_jiggled_pass_restricts_the_parameter_to_the_limits() {
        let (mut s, g, _, coincidents) = processed();
        s.globals.apply_state = ApplyState(5);
        let state = s.globals.apply_state;
        for &d in &coincidents {
            let end = s.d_nodes[d].data.parameters[0]
                .as_mut()
                .expect("a help parameter on the spline");
            end.help.set_value(state, 1.5);
        }
        s.update_parametric_help_data(g);
        for &d in &coincidents {
            let end = s.d_nodes[d].data.parameters[0].expect("a help parameter on the spline");
            assert_eq!(end.help.parameter(state, true), 1.0);
        }
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_help_data_with_the_best_code_keeps_a_locked_end() {
        // Slot 201 refreshes only an end that is not locked: the locked ends of the implied COINCIDENT nodes of a
        // clamped spline do not change (measured in the CAD model of the seed 11651).
        let (mut s, g, _, _) = processed();
        s.globals.use_best_code = true;
        let coincidents: Vec<_> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .filter(|&d| s.d_nodes[d].kind == crate::model::kinds::ConstraintKind::COINCIDENT)
            .collect();
        assert_eq!(coincidents.len(), 2);
        let locked: Vec<_> = coincidents.iter().map(|&d| s.d_nodes[d].data).collect();
        assert!(
            locked
                .iter()
                .all(|data| data.parameters[0].is_some_and(|end| end.help.locked()))
        );
        s.update_parametric_help_data(g);
        let after: Vec<_> = coincidents.iter().map(|&d| s.d_nodes[d].data).collect();
        assert_eq!(after, locked);
        assert!(s.app.take_log().is_empty());
    }

    /// A split control point goes onto the substitution stack, and its original gets the bit 0x40000: the original
    /// then gives the split child. The clear removes the stack and the bit of the child, and the bit of the original
    /// stays.
    #[test]
    fn a_split_control_point_is_a_transform_substitution_until_the_clear() {
        let (mut s, g, points, _) = processed();
        s.split_nodes.parent.insert(points[1], points[0]);
        let p = s.partition_of(g);
        s.regen_para_transform_subs(g);
        assert_eq!(s.partitions[p].transform_substitutions, [points[1]]);
        assert_ne!(s.g_nodes[points[0]].flags & TRANSFORM_SUBSTITUTED, 0);
        assert_eq!(s.find_substitute(p, points[0]), points[1]);
        assert_eq!(s.find_substitute(p, points[2]), points[2]);
        s.clear_transform_substitutions(p);
        assert!(s.partitions[p].transform_substitutions.is_empty());
        assert_eq!(s.find_substitute(p, points[0]), points[0]);
        assert_ne!(s.g_nodes[points[0]].flags & TRANSFORM_SUBSTITUTED, 0);
        assert_eq!(s.g_nodes[points[1]].flags & TRANSFORM_SUBSTITUTED, 0);
    }

    #[test]
    fn the_update_of_the_parameters_with_a1_reads_only_the_end_on_the_spline() {
        let (mut s, _, d) = coincident(0.25);
        s.d_nodes[d].data.parameters[1] = Some(crate::model::help_parameter::ParameterEnd::new(false));
        let ad = s.d_nodes[d].app.addr();
        s.app.help_parameters.borrow_mut().insert((ad, 5), 0.75);
        s.dimension_update_parameters(VNode::D(d), true, false);
        assert_eq!(s.app.take_log(), [format!("dimension_parameter({ad}, 5)")]);
        let state = s.globals.apply_state;
        let end = s.d_nodes[d].data.parameters[0].expect("a help parameter");
        assert_eq!(end.help.parameter(state, true), 0.75);
        assert_eq!(s.n_help_points(d), 2);
    }
}
