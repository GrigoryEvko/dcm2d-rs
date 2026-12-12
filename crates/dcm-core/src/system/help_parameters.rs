//! The help parameters of the dimension ends on an ellipse: `add_d` makes them, `ellipse_dimension_parameter`
//! refreshes them, and the output sends them. Also the help point class of a d node (notes sections 57 and 123.4).
//!
//! The original reads the parameter of an ellipse end three times in `add_d` (measured):
//!
//! 1. `DCM2_encode_help_points` (0x383710) from `new_dd_from_hps`: refer to `System::ellipse_end_has_parameter`
//! 2. `DCM2_dimension_data::initialise` (0x384ae0) from `just_constructed`: `System::initialise_dimension_ends`
//! 3. `DCM2_dimension_data::update_cache` (0x385740): `System::update_cached_help_points`.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode, VNode};
use crate::model::arena::Id;
use crate::model::help_parameter::{ParameterEnd, ParametricLimits};
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::view::ApplyState;

/// The types of `DCM2_new_help_point` (0x61c610) that get a help parameter: the mask 0x3C0078.
const HELP_PARAMETER_TYPES: u32 = 0x003C_0078;
/// The types whose `requires_parameter` (slot 84, 0x770540) is true: the mask 0x340070.
const PARAMETER_TYPES: u32 = 0x0034_0070;
/// The key of option 10140 (`FINCREMENTAL_HP_UPDATE`).
const INCREMENTAL_HP_UPDATE: i32 = 10140;

/// Return `true` if a raw geometry type is a bit of a mask of the types 0 to 21.
fn in_mask(kind: GeometryKind, mask: u32) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t <= 21 && mask & (1 << t) != 0)
}

/// Return `true` for an ellipse or an offset ellipse: the type with bit 4 clear is 3.
const fn is_ellipse_type(kind: GeometryKind) -> bool {
    kind.0 & !16 == 3
}

/// The flag word +36 after `DCM2_dim_end::inter_eq_current()` (0x3897e0): bit 1 gets bit 0, and the other bits do not
/// change (the `or 2`, the `and ~2`, and the `cmovnz` at 0x3897e7 thru 0x3897f0). O(1).
#[must_use]
pub const fn inter_eq_current_end_mask(mask: u32) -> u32 {
    if mask & 1 != 0 { mask | 2 } else { mask & !2 }
}

/// `DCM2_dimension_data::inter_eq_current()` (0x3861f0): `DCM2_dim_end::inter_eq_current` (0x3897e0) on the dim end
/// at +32, then on the dim end at +40, if the end is not null. The port keeps a dim end with a help object in
/// `DimensionData::parameters` or `DimensionData::vectors`. O(1).
///
/// `DCM2_v_node::inter_eq_current` (0xb86220) calls this function on the data (+112) of each d node of the dimension
/// list (`DCM2_d_node_list::inter_eq_current`, 0x72e010) and of each r node of the radius list (0x72ee20). Measured with
/// a `gdb` watchpoint on +36 of the dim end of the ellipse in `b3_ellipse_point_radii`: the `prepare` of the second
/// `DCM_re_evaluate` (step 24) changes the word from 1 to 3 here (0x3897f6).
pub fn dimension_data_inter_eq_current(data: &mut crate::model::dimension::DimensionData) {
    for end in 0..2 {
        if let Some(e) = data.parameters[end].as_mut() {
            e.mask = inter_eq_current_end_mask(e.mask);
        }
        if let Some(e) = data.vectors[end].as_mut() {
            e.mask = inter_eq_current_end_mask(e.mask);
        }
    }
}

impl<F: Application> System<F> {
    /// The ellipse step of `DCM2_encode_help_points` (0x383710) for an end `g` of the dimension `ad`:
    /// `DCM2_frustum_wrapper::ellipse_dimension_parameter(ad, g, false, globals)` (0x55fdb0). The result is `true`
    /// if the answer is 0 (`DCM_ELLIPSE_PARAMETER_PARAMETER`, `setz` at 0x55fe25). O(1).
    pub(crate) fn ellipse_end_has_parameter(&self, ad: AppPtr, g: AppPtr) -> bool {
        self.app.ellipse_dimension_parameter(ad, g).0.0 == 0
    }

    /// Return the end of a help parameter for the end `i` of a new dimension: `DCM2_dim_end(g, data, true)` (0x3892a0)
    /// with `DCM2_new_help_point(g, t == 25)` (0x61c610), or `None` for a geometry type that gets a help vector. O(1).
    pub(crate) fn new_parameter_end(&self, kind: ConstraintKind, g: Id<GNode>) -> Option<ParameterEnd> {
        in_mask(self.geometry(g).kind, HELP_PARAMETER_TYPES).then(|| ParameterEnd::new(kind.0 == 25))
    }

    /// Return the end of a help vector for an end of a new dimension on `g`: `DCM2_dim_end(g, data, true)` (0x3892a0)
    /// with `DCM2_new_help_point` (0x61c610) of a type of the mask 0x2031007 ([`VectorEnd::new`]), or `None` for a
    /// type that gets a help parameter or no help object. O(1).
    pub(crate) fn new_vector_end(&self, g: Id<GNode>) -> Option<VectorEnd> {
        VectorEnd::new(self.geometry(g).kind)
    }

    /// The application pointer of the dimension of a v node.
    fn dimension_app(&self, v: VNode) -> dcm_types::AppPtr {
        match v {
            VNode::D(d) => self.d_nodes[d].app,
            VNode::R(r) => self.r_nodes[r].app,
        }
    }

    /// Return the g node of the end `i` of a v node: the bond +120 (0) or its pair (1) of a d node. The end of a t d
    /// node on a t node gives the curve of the t node (slot 377): the constructors of `DCM2_t_d_node` (0xaf2550,
    /// 0xaf2720) give the geometry of the curve to the help objects.
    ///
    /// # Panics
    ///
    /// For an r node (a CURVE_LENGTH with a help parameter, task B.3).
    fn end_g_node(&self, v: VNode, i: usize) -> Id<GNode> {
        match v {
            VNode::D(d) => {
                let g = self.bonds[self.d_nodes[d].bonds[i]].g_node;
                if self.d_nodes[d].t_d.is_some() {
                    self.t_end_geometry_node(g)
                } else {
                    g
                }
            }
            VNode::R(_) => panic!("the help parameter of an r node (CURVE_LENGTH) comes with task B.3"),
        }
    }

    /// Return the g node of the geometry of the help object of the end `i` of a v node (`DCM2_help_parameter` +64).
    /// If the geometry of the end g node ([`Self::end_g_node`]) is a copy (`DCM2_copy_geometry` +392), the g node of
    /// its original, else the end g node. O(n) in the g nodes for a copy, else O(1).
    ///
    /// The constructor of the help object keeps the geometry, and `DCM2_help_parameter::reset_parametric` (slot 32,
    /// 0x61d3a0) is the only other writer of +64. Thus a bond that moves onto a copy does not change it. Measured with
    /// `gdb` in the generated model of the seed 29 (the profile `wide`): the COINCIDENT of a point and an ellipse, and
    /// an internal d node of the type 53 on the same ellipse, have a copy of the ellipse at their bond, and
    /// `DCM2_help_parameter::jiggle` (0x61b850) evaluates the ellipse, not the copy.
    ///
    /// # Panics
    ///
    /// As [`Self::end_g_node`].
    fn help_g_node(&self, v: VNode, i: usize) -> Id<GNode> {
        let end = self.end_g_node(v, i);
        let Some(original) = self.geometries[self.g_nodes[end].geometry].original else {
            return end;
        };
        self.g_nodes
            .iter()
            .find_map(|(g, node)| (node.geometry == original).then_some(g))
            .unwrap_or(end)
    }

    /// The help parameter part of `DCM2_dimension_data::initialise(a1, a2)` (0x384ae0) after the roots: slot 17
    /// (`reset_help_points(true, a2)`, 0x37fe20) on the two ends, then `DCM2_dim_end::initialise` (0x3892f0) on the
    /// two ends. O(1).
    ///
    /// `DCM2_dim_end::reset_help_points(true, a2)` (0x3899b0) of an end with a help object: +32 of the help object = 0.
    /// If +28 is not 1: `reset_for_compute`, bit 0 of +36 clears, and if the help object is not locked and `a2` is
    /// `false`, the refresh `update_hp_cache(end, false)` runs (the argument `a1` = `true` passes the state test).
    /// Then `initialise` of the help parameter ([`ParameterEnd::initialise`]) or of the help vector
    /// ([`VectorEnd::initialise`]).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::reset_end_help_points`].
    pub(crate) fn initialise_dimension_ends(&mut self, v: VNode, a2: bool) {
        self.reset_help_points(v, true, a2);
        let data = self.data_mut(v);
        for end in data.parameters.iter_mut().flatten() {
            end.initialise();
        }
        for end in data.vectors.iter_mut().flatten() {
            end.initialise();
        }
    }

    /// Slot 17 of the dimension data of `v`, `reset_help_points(a1, a2)`. O(1).
    ///
    /// The base class (0x37fe20) calls [`Self::reset_end_help_points`] on end 0, then on end 1. A
    /// `DCM2_single_geometry_dimension_data` has its own slot ([`Self::single_reset_help_points`]).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::reset_end_help_points`].
    pub(crate) fn reset_help_points(&mut self, v: VNode, a1: bool, a2: bool) {
        if let Some(d) = self.single_geometry_d(v) {
            self.single_reset_help_points(d, a1, a2);
            return;
        }
        for i in 0..2 {
            self.reset_end_help_points(v, i, a1, a2);
        }
    }

    /// Return the d node of `v` if its dimension data is a `DCM2_single_geometry_dimension_data` (slot 6,
    /// `single_geometry`, gives 1). O(1).
    pub(crate) fn single_geometry_d(&self, v: VNode) -> Option<Id<DNode>> {
        match v {
            VNode::D(d) if self.d_nodes[d].data.single_geometry => Some(d),
            _ => None,
        }
    }

    /// `DCM2_dim_end::reset_help_points(a1, a2)` (0x3899b0) of the end `i` of `v`. O(1).
    ///
    /// 1. +32 of the help object becomes 0. A help object with +28 = 1 has no other change.
    /// 2. Slot 23 in the apply-transforms state ([`crate::model::help_parameter::HelpParameter::reset_for_compute`] or
    ///    [`VectorEnd::reset_for_compute`]), and bit 0 of the end +36 clears.
    /// 3. If `a2` is `false`, and `a1` is `true` or the state is not 4, 5, 8, or 13 (the mask 8496, an unsigned
    ///    compare): slot 1 of the dimension data, `update_hp_cache(end, !a1)` ([`Self::update_hp_cache`]), unless bit
    ///    3 of +36 is set. After step 1, +28 and +32 are not 1, thus the locked tests of the original pass.
    ///
    /// An end with no help object has no change.
    ///
    /// # Panics
    ///
    /// For a help point bit with no help object (the dimension data of `new_dd_from_hps`, which keeps no end), and for
    /// the stops of [`Self::update_hp_cache`].
    pub(crate) fn reset_end_help_points(&mut self, v: VNode, i: usize, a1: bool, a2: bool) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let data = self.data_mut(v);
        let mask = if let Some(end) = data.parameters[i].as_mut() {
            end.help.dword_32 = 0;
            if end.help.dword_28 == 1 {
                return;
            }
            end.help.reset_for_compute(state, undone);
            end.mask &= !1;
            end.mask
        } else if let Some(end) = data.vectors[i].as_mut() {
            end.dword_32 = 0;
            if end.dword_28 == 1 {
                return;
            }
            end.reset_for_compute(state, undone);
            end.mask &= !1;
            end.mask
        } else {
            assert!(
                !data.help_points[i],
                "reset_help_points (0x3899b0) of a help point bit with no help object comes with task G.7"
            );
            return;
        };
        let composed = u32::try_from(state.0).is_ok_and(|s| s <= 13 && (8496_u64 >> s) & 1 == 1);
        if !a2 && (a1 || !composed) && mask & 8 == 0 {
            self.update_hp_cache(v, i, !a1);
        }
    }

    /// `DCM2_dimension_data::reset_all_locked_help()` (slot 20, 0x37ffc0): `DCM2_dim_end::reset_locked_help`
    /// (0x389b40) on end 0, then end 1. O(1).
    ///
    /// An end whose help object has +28 or +32 equal to 1 calls [`Self::update_hp_cache`] with the byte +371 of the
    /// manager globals (the dim end +0 is the dimension data +16), and sets bit 0 of +36. The other ends do not change.
    /// Only `DCM2_profile_itf_impl::set_pgm_main_solving_loop_flag` (0x80e4b0, slot 106) writes that byte
    /// ([`crate::pgm::Pgm::main_solving_loop`]), thus it is 0 with no PGM (measured in `x2_comsol_spline`). In the pgm
    /// seed 3209 the byte stays 1 after slot 106, and the `DCM_re_evaluate` after it skips the refresh of the locked
    /// help parameters.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::update_hp_cache`].
    pub(crate) fn reset_all_locked_help(&mut self, v: VNode) {
        if let Some(d) = self.single_geometry_d(v) {
            self.single_reset_all_locked_help(d);
            return;
        }
        for i in 0..2 {
            self.reset_locked_help_end(v, i);
        }
    }

    /// `DCM2_dim_end::reset_locked_help()` (0x389b40) of the end `i` of `v`. O(1).
    ///
    /// An end whose help object has +28 or +32 equal to 1 calls [`Self::update_hp_cache`] with the byte +371 of the
    /// manager globals (refer to [`Self::reset_all_locked_help`]), and sets bit 0 of +36. The other
    /// ends do not change. `DCM2_dimension_data::reset_locked_help(a1)` (slot 21, 0x37ff90) calls this function on
    /// the end 0 (+32) for `a1` = `true`, else on the end 1 (+40).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::update_hp_cache`].
    pub(crate) fn reset_locked_help_end(&mut self, v: VNode, i: usize) {
        if let Some(d) = self.single_geometry_d(v) {
            self.single_reset_locked_help(d, i == 0);
            return;
        }
        let data = self.data(v);
        let locked = data.parameters[i].is_some_and(|end| end.help.locked())
            || data.vectors[i].as_ref().is_some_and(VectorEnd::locked);
        if !locked {
            return;
        }
        self.update_hp_cache(v, i, self.pgm.main_solving_loop);
        let data = self.data_mut(v);
        if let Some(end) = data.parameters[i].as_mut() {
            end.mask |= 1;
        } else if let Some(end) = data.vectors[i].as_mut() {
            end.mask |= 1;
        }
    }

    /// `DCM2_dimension_data::update_cached_help_points()` (slot 19, 0x37fe70), which
    /// `DCM2_dimension_data::update_cache` (0x385740) calls first if option 10140 is on:
    /// `DCM2_dim_end::update_my_hp_cache(false)` (0x389af0) on the two ends. O(1).
    ///
    /// `update_my_hp_cache(false)` refreshes an end with a help object unless bit 3 of +36 is set. An end with no help
    /// object has no refresh.
    ///
    /// # Panics
    ///
    /// For a help point bit with no help object (the dimension data of `new_dd_from_hps`), and for the stops of
    /// [`Self::update_hp_cache`].
    pub(crate) fn update_cached_help_points(&mut self, v: VNode) {
        if !self.globals.options.flag(INCREMENTAL_HP_UPDATE) {
            return;
        }
        if let Some(d) = self.single_geometry_d(v) {
            self.single_update_cached_help_points(d);
            return;
        }
        for i in 0..2 {
            let data = self.data(v);
            let mask = data.parameters[i]
                .map(|end| end.mask)
                .or_else(|| data.vectors[i].map(|end| end.mask));
            match mask {
                Some(mask) if mask & 8 == 0 => self.update_hp_cache(v, i, false),
                Some(_) => {}
                None => assert!(
                    !data.help_points[i],
                    "the refresh of a help point bit with no help object (update_hp_cache) comes with task G.7"
                ),
            }
        }
    }

    /// `DCM2_dimension_data::update_hp_cache(end, a2)` (0x386960) for the help parameter end `i` of `v`. O(1).
    ///
    /// The end refreshes unless bit 3 of +36 is set, or `a2` is `true` and the parameter is locked. The parameter of
    /// an ellipse comes from `frustum_dimension_parameter` (0x386860): the callback `ellipse_dimension_parameter`
    /// through the wrapper 0x55fe50, with the result `answer != 1`. Then `a2` = `true` writes
    /// `set_value(map_to_parametric_limits(t))` (slots 15 and 30), and `a2` = `false` writes `new_parameter(t)` (slot 8).
    /// Then `store_in_cache` gives the help object an entry in the help point positions cache of the PGM (manager
    /// globals +360), if the cache exists and the help object has no entry (`System::store_help_in_cache`).
    ///
    /// # Panics
    ///
    /// For an internal `DCM2_directed_dimension` source (data +136, task B.2), a geometry with `requires_parameter` (a spline or a curve, task
    /// B.3), the PGM frustum (data +120 bit 0x20), and the answer `DCM_ELLIPSE_PARAMETER_VECTOR`, which computes the
    /// parameter from `dimension_point` (task B.3).
    /// A geometry with `requires_parameter` goes to `System::update_curve_hp_cache` before these stops.
    pub(crate) fn update_hp_cache(&mut self, v: VNode, i: usize, a2: bool) {
        if let Some(d) = self.single_geometry_d(v) {
            self.single_update_hp_cache(d, i, a2);
            return;
        }
        let data = self.data(v);
        let (mask, locked) = match (data.parameters[i], data.vectors[i]) {
            (Some(end), _) => (end.mask, end.help.locked()),
            (None, Some(end)) => (end.mask, end.locked()),
            (None, None) => (0, false),
        };
        self.update_hp_cache_of_end(v, i, a2);
        // Each path that refreshes the help object ends with `DCM2_help_point::store_in_cache` (0x61c460) into the
        // help point positions cache of the PGM (manager globals +360).
        if mask & 8 == 0 && !(a2 && locked) && self.pgm.positions.is_some() {
            match v {
                VNode::D(d) => self.store_help_in_cache(d, i),
                VNode::R(_) => crate::pgm::not_ported(
                    "store_in_cache of the help object of an r node (the help point positions cache of the PGM)",
                    0x61_c460,
                ),
            }
        }
    }

    /// The refresh of [`Self::update_hp_cache`] before `store_in_cache`. O(1).
    fn update_hp_cache_of_end(&mut self, v: VNode, i: usize, a2: bool) {
        let data = self.data(v);
        if data.vectors[i].is_some() {
            self.update_vector_hp_cache(v, i, a2);
            return;
        }
        let Some(end) = data.parameters[i] else {
            panic!("update_hp_cache (0x386960) of an end with no help object comes with task G.7")
        };
        if end.mask & 8 != 0 || (a2 && end.help.locked()) {
            return;
        }
        if self.help_point_source_update(v, i, a2) {
            return;
        }
        // Slot 20 of the plain `DCM2_dimension` of `make_internal` (0x37f5d0) gives 0: the path of the application.
        assert!(
            self.data(v).internal_direction.is_none(),
            "update_hp_cache (0x386960) with a DCM2_directed_dimension at +136 comes with task B.2"
        );
        let g = self.end_g_node(v, i);
        if in_mask(self.geometry(g).kind, PARAMETER_TYPES) {
            self.update_curve_hp_cache(v, i, g, a2);
            return;
        }
        let geometry = self.geometry(g);
        assert!(
            !in_mask(geometry.kind, PARAMETER_TYPES),
            "dimension_parameter of a spline or a curve in update_hp_cache (0x386960) comes with task B.3"
        );
        assert!(
            is_ellipse_type(geometry.kind),
            "update_hp_cache (0x386960) of a help parameter on the type {} comes with task B.3",
            geometry.kind.0
        );
        assert!(
            self.data(v).flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0,
            "the PGM frustum of ellipse_dimension_parameter (0x55fe50) comes with task B.3"
        );
        let ad = match v {
            VNode::D(d) => self.d_nodes[d].app,
            VNode::R(r) => self.r_nodes[r].app,
        };
        let (answer, t) = self.app.ellipse_dimension_parameter(ad, geometry.app);
        assert!(
            answer.0 != 1,
            "the VECTOR answer of ellipse_dimension_parameter in update_hp_cache (0x386960) comes with task B.3"
        );
        let limits = ParametricLimits::ELLIPSE;
        let tol = self.globals.resolutions.relative;
        let state = self.globals.apply_state;
        let Some(end) = self.data_mut(v).parameters[i].as_mut() else {
            unreachable!("the end has a help parameter")
        };
        if a2 {
            let t = end.help.map_to_parametric_limits(t, limits, tol);
            end.help.set_value(state, t);
        } else {
            end.help.new_parameter(t, limits, tol);
        }
    }

    /// The help vector path of `DCM2_dimension_data::update_hp_cache(end, a2)` (0x386960) for the end `i` of `v`.
    /// O(1).
    ///
    /// The end refreshes unless bit 3 of +36 is set, or `a2` is `true` and the vector is locked. A type of the mask
    /// 0x2031007 has no `requires_parameter` (slot 84) and is not an ellipse, thus the refresh is the last path of the
    /// original (0x386960, the decompiled lines 76 to 86): in a `DCM2_apply_transforms` of the state 0,
    /// `frustum_dimension_point(first)` (0x3860c0) asks `dimension_point` for the geometry of the end. Then `a2` =
    /// `true` writes `set_value(point)` (slot 29) in the state 0, thus into slot 0, and `a2` = `false` writes
    /// `new_vector(point)` (slot 7). [`Self::update_hp_cache`] then does `store_in_cache`.
    ///
    /// # Panics
    ///
    /// For an internal `DCM2_directed_dimension` source (data +136, task B.2), for the EQUAL_DISTANCE type 13
    /// (`equal_distance_dimension_point`, task B.4), for the PGM frustum (data +120 bit 0x20, task B.3), and for a `dimension_point` that gives no point
    /// (the debug message of 0x3860c0, task G.7).
    fn update_vector_hp_cache(&mut self, v: VNode, i: usize, a2: bool) {
        let data = self.data(v);
        let Some(end) = data.vectors[i] else {
            unreachable!("the caller found a help vector")
        };
        if end.mask & 8 != 0 || (a2 && end.locked()) {
            return;
        }
        if let Some(source) = data.vector_source[i] {
            // A `DCM2_help_point_dimension` at +136 with a help vector on the geometry of the end (slot 20,
            // `dimension_point(null, g)`, 0x380800): with `a2` false, `new_value` of the end gives the base the vector
            // of the source. With `a2` true, slot 21 (`set_dimension_point`) gives the source the vector of the end.
            let state = self.globals.apply_state;
            let data = self.data_mut(v);
            if a2 {
                let vector = end.vector(state, true);
                if let Some(s) = data.vector_source[i].as_mut() {
                    s.set_value(state, vector);
                }
            } else if let Some(e) = data.vectors[i].as_mut() {
                e.new_vector(source.vector(state, true));
            }
            return;
        }
        // The internal source (+136) of a d node with a variable is the `DCM2_dimension` of `make_internal` (0x3848f0,
        // vtable 0xd8dc98). Its slot 20 (`dimension_point`, 0x37f5d0) gives 0, thus the path of the application
        // follows (measured in `x2_comsol_params`, step 130). The d node of a free p node with terms gets the same
        // source (`initialise_before_preprocess`, 0x858500). The `DCM2_directed_dimension` of `DCM_check_directed` is
        // not measured.
        assert!(
            data.internal_direction.is_none(),
            "update_hp_cache (0x386960) with a DCM2_directed_dimension at +136 comes with task B.2"
        );
        assert!(
            data.kind != ConstraintKind::EQUAL_DISTANCE,
            "equal_distance_dimension_point of frustum_dimension_point (0x3860c0) comes with task B.4"
        );
        assert!(
            data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0,
            "the PGM frustum of DCM2_frustum_wrapper::dimension_point (0x55e490) comes with task B.3"
        );
        let g_app = self.geometry(self.end_g_node(v, i)).app;
        let ad = self.dimension_app(v);
        // The value reads of the geometries with no cache come before this callback in the original.
        self.send_frustum_reads();
        let Some([x, y]) = self.app.dimension_point(ad, g_app) else {
            panic!(
                "the debug message \"dimension_point should return DCM_TRUE and a position\" of \
                 frustum_dimension_point (0x3860c0) comes with task G.7"
            )
        };
        let point = d3u::geom::Vec2::new(x, y);
        let Some(end) = self.data_mut(v).vectors[i].as_mut() else {
            unreachable!("the end has a help vector")
        };
        if a2 {
            end.set_value(ApplyState(0), point);
        } else {
            end.new_vector(point);
        }
    }

    /// `DCM2_dim_end::output()` (0x389650) of the help parameter end `i` of `v` after an evaluation. O(1).
    ///
    /// +32 of the help object = 0, and `set_parametric_end(0)` (slot 14). Unless option 1038200 is on (the manager
    /// globals byte +32 is 0 in the port), `output_help_point_status` (0x389420) runs. A help point dimension at the
    /// data +136 (`DimensionData::help_point_source`) with a help point on the geometry of the end gives the status 0
    /// at once. `gdb` measured two calls with an object at +136 in the output of each `re_evaluate` of
    /// `b3_comsol_spline` (the spline ends of the implied COINCIDENT nodes), and the record has no callback there.
    /// Else the function compares the parameter of the
    /// application with `parameter(true)` of the help object: `frustum_dimension_parameter` (0x386860) gives the
    /// callback `dimension_parameter` for a parametric curve (slot 84, a spline, [`Self::curve_dimension_parameter`])
    /// and `ellipse_dimension_parameter` for an ellipse. The two values go into
    /// the period first, unless the geometry has limits or the parameter is unmapped. A difference more than the
    /// parameter accuracy of the geometry ([`ParametricLimits::accuracy`]) sends `dimension_parameter_update` with
    /// `parameter(true)` (`frustum_output_dimension_parameter`, 0x385fc0). Then `update_some_caches_post_evaluation`
    /// (0x5a6a10, the bytes +254 set and +32 clear, measured) runs slot 6 (`new_value`): the base gets
    /// `parameter(true)`.
    ///
    /// # Panics
    ///
    /// For an end with no help parameter (task G.7), an internal directed source (task B.2), and the paths of
    /// [`Self::update_hp_cache`] that come with task B.3 (a spline, the PGM frustum, and the answer `VECTOR`).
    pub(crate) fn output_parameter_end(&mut self, v: VNode, i: usize) {
        assert!(
            self.single_geometry_d(v).is_none(),
            "DCM2_dim_end::output (0x389650) of one end of a single geometry dimension data (slot 14, 0x3800b0) comes \
             with task B.3"
        );
        let state = self.globals.apply_state;
        let Some(end) = self.data_mut(v).parameters[i].as_mut() else {
            panic!("DCM2_dim_end::output (0x389650) of a help point comes with task G.7")
        };
        end.help.dword_32 = 0;
        end.help.parametric_end = 0;
        let help = end.help;
        // A help point dimension at +136 with a help point on the geometry of the end (slot 20, `dimension_point(null,
        // g)`, 0x380800) gives the status 0 at once: no callback.
        let sourced = self.data(v).help_point_source[i].is_some();
        if !sourced && !self.globals.options.flag(crate::options::keys::VTK_FRUSTUM_MODE) {
            let data = self.data(v);
            // Slot 20 of the internal source (`dimension_point(null, g)`) of `make_internal` (0x3848f0), a plain
            // `DCM2_dimension`, is 0x37f5d0: it gives 0, thus the status comes from the callbacks.
            assert!(
                data.internal_direction.is_none(),
                "output_help_point_status (0x389420) with a DCM2_directed_dimension at +136 comes with task B.2"
            );
            assert!(
                data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0,
                "the PGM frustum of ellipse_dimension_parameter (0x55fe50) comes with task B.3"
            );
            let g = self.end_g_node(v, i);
            let geometry = self.geometry(g);
            let (kind, g_app) = (geometry.kind, geometry.app);
            let ad = match v {
                VNode::D(d) => self.d_nodes[d].app,
                VNode::R(r) => self.r_nodes[r].app,
            };
            let (app_t, limits) = if in_mask(kind, PARAMETER_TYPES) {
                // Slot 84 is true: the callback `dimension_parameter` of `frustum_dimension_parameter` (0x386860).
                assert!(
                    data.kind != ConstraintKind::EQUAL_DISTANCE,
                    "equal_distance_dimension_parameter in output_help_point_status (0x389420) comes with task B.4"
                );
                self.curve_dimension_parameter(ad, g)
            } else {
                assert!(
                    is_ellipse_type(kind),
                    "output_help_point_status (0x389420) of a help parameter on the type {} comes with task B.3",
                    kind.0
                );
                let (answer, app_t) = self.app.ellipse_dimension_parameter(ad, g_app);
                assert!(
                    answer.0 != 1,
                    "the VECTOR answer of ellipse_dimension_parameter in output_help_point_status (0x389420) comes \
                     with task B.3"
                );
                (app_t, ParametricLimits::ELLIPSE)
            };
            let tol = self.globals.resolutions.relative;
            let t = help.parameter(state, true);
            let (a, b) = if limits.limited || help.unmapped {
                (app_t, t)
            } else {
                (
                    help.map_to_parametric_limits(app_t, limits, tol),
                    help.map_to_parametric_limits(t, limits, tol),
                )
            };
            if (a - b).abs() > limits.accuracy(tol) {
                self.app.dimension_parameter_update(t, ad, g_app);
            }
        }
        if let Some(end) = self.data_mut(v).parameters[i].as_mut() {
            end.help.base = end.help.parameter(state, true);
        }
    }

    /// The help point step of `App_outputter::execute` (0x634fe0, lines 21 and 22): `DCM2_d_node_list::output_help_points`
    /// on the dimension list (+104) and then on the system dimension list (+144) of `p`, each from the head. Each d node
    /// outputs its end 0, then its end 1 (`DCM2_dimension_data::output`, 0x380020). An end with no help point has no
    /// output. O(n) in the d nodes. An end with a help vector goes to [`Self::output_vector_end`].
    ///
    /// Then, if the data has an object at +136, slot 21 of that object (`set_dimension_point(help, g)`) gets the help
    /// object (+24) and the geometry (+16) of end 0, then of end 1, for each end with a help object. The slot of a
    /// `DCM2_dimension` (0x37f5d0) does nothing. The slot of a `DCM2_help_point_dimension` (the virtual thunk 0x3825d0
    /// of 0x3808b0) gives the help point of the source on the same geometry slot 28
    /// (`DCM2_help_parameter::set_value(help)`, 0x61aac0): refer to [`Self::help_point_source_update`] with `a2`. `gdb`
    /// measured the six calls of the first `re_evaluate` of `x2_comsol_spline`, each in the state 4, in the sequence of
    /// the port: the source of the help point of each implied or interpolation COINCIDENT gets slot 0 = 0.0 and +72 = 2.
    ///
    /// The original also tests and sets the bit 3 of the data flags (+120, the output is done). `App_outputter::execute`
    /// clears it with `DCM2_d_node_list::reset_done_output` (0x72dd50) on the two lists immediately after this step.
    /// Thus the bit stops only a second output of one dimension data in this walk. `gdb` measured
    /// `DCM2_dimension_data::output` in `x2_comsol_spline`, `b3_comsol_spline`, `cb_spline_status`,
    /// `b4_equal_distance`, `b4_equal_radius`, `cb_equal_distance_half_space`, `e2_equal_parameter`, and the CAD models
    /// of the seeds 11172, 6281, and 868: no call of the 811 calls starts with the bit set, thus the port does not keep
    /// the bit. Open: `DCM2_equal_dimension_d_node::output_help_points` (0x4619c0) also outputs the second data (+328) of
    /// the d node, which this function does not output.
    ///
    /// # Panics
    ///
    /// For an end with a help point and no help object (task G.7), for a help vector end with a help point of the
    /// source (task B.3), and for the stops of [`Self::output_parameter_end`] and [`Self::output_vector_end`].
    pub(crate) fn output_help_points(&mut self, p: Id<super::Partition>) {
        let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
        for list in lists {
            for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list) {
                if self.d_nodes[d].data.single_geometry {
                    // Slot 14 of a `DCM2_single_geometry_dimension_data` (0x3800b0) outputs the two ends together.
                    // Its data has no object at +136, thus slot 21 of that object does not occur.
                    assert!(
                        self.d_nodes[d].data.internal_source.is_none(),
                        "an internal dimension (+136) of a single geometry dimension data in output (0x3800b0) comes \
                         with task B.3"
                    );
                    self.single_output(d);
                    continue;
                }
                for i in 0..2 {
                    let data = &self.d_nodes[d].data;
                    if data.parameters[i].is_some() {
                        self.output_parameter_end(VNode::D(d), i);
                    } else if data.vectors[i].is_some() {
                        self.output_vector_end(d, i);
                    } else {
                        assert!(
                            !data.help_points[i],
                            "DCM2_dim_end::output (0x389650) of a help point comes with task G.7"
                        );
                    }
                }
                for i in 0..2 {
                    let data = &self.d_nodes[d].data;
                    assert!(
                        data.vectors[i].is_none() || data.help_point_source[i].is_none(),
                        "set_dimension_point (0x3808b0) of a help vector end in DCM2_dimension_data::output (0x380020) \
                         comes with task B.3"
                    );
                    if data.parameters[i].is_some() {
                        self.help_point_source_update(VNode::D(d), i, true);
                    } else if let (Some(end), Some(_)) = (data.vectors[i], data.vector_source[i]) {
                        // Slot 21 of a `DCM2_help_point_dimension` with a help vector on the geometry of the end: the
                        // source gets `vector(true)` of the help object (slot 28, `set_value`).
                        let state = self.globals.apply_state;
                        let vector = end.vector(state, true);
                        if let Some(source) = self.d_nodes[d].data.vector_source[i].as_mut() {
                            source.set_value(state, vector);
                        }
                    }
                }
            }
        }
    }

    /// `DCM2_dimension_data::jiggle_help_points(jiggler, size)` (0x387320) of the d node `d`, from slot 116
    /// (`DCM2_d_node::jiggle_help_points`, 0x416d00) in `jiggle_resolved_list`. O(1).
    ///
    /// For end 0, then end 1 (`DCM2_dim_end::jiggle_help_points`, 0x389bf0): a help parameter that is not locked gets
    /// `DCM2_help_parameter::jiggle(factor, size)` (0x61b850) with the factor of the jiggler, and then the jiggler
    /// increments its factor. The jiggle of an ellipse parameter t (`mapped_parameter` and `unmapped_parameter` have no
    /// effect with no discontinuity):
    ///
    /// 1. v = |P′(t)| (slot 61 with `true`) of the geometry of the help object ([`Self::help_g_node`]). If Lg > v,
    ///    v = (2π − 0) × 0.01.
    /// 2. s = ((factor + 1) × 1.97865342) × (size / v). If s > π/2, s = `map_into_range(s, 0, π/4)`.
    /// 3. s is negated if 0.5 < factor. Then `set_value(map_to_parametric_limits(s + t))`.
    ///
    /// Slot 116 then calls slot 383 on the p node (+80) of each of the two bonds. The port makes no p node (the add of
    /// a p node stops at `DCM2_combination_ok_for_p_node`, 0x856090), thus that step is open (task B.3, the p nodes on
    /// curves). `mapped_parameter` and `unmapped_parameter` are taken as the identity, because the discontinuity map
    /// of an ellipse has no entry (an interpretation from the first lines of 0x3c1xxx and the measured result).
    ///
    /// A help vector that is not locked does not move (slot 31 is empty), but the jiggler increments its factor. A
    /// help parameter of a spline, a parametric curve, or a conic gets
    /// [`crate::construct::spline_root::spline_jiggle_value`].
    ///
    /// # Panics
    ///
    /// For a help point bit with no help object, and for a help parameter on a geometry that is not an ellipse, a
    /// spline, a parametric curve, or a conic (task B.3).
    pub(crate) fn jiggle_help_points(&mut self, d: Id<DNode>, jiggler: &mut super::jiggle::Jiggler, size: f64) {
        let v = VNode::D(d);
        for i in 0..2 {
            let Some(end) = self.data(v).parameters[i] else {
                // A help vector that is not locked gets slot 31 (`DCM2_help_vector::jiggle`, 0x619b60), which is
                // empty, and then the jiggler increments its factor.
                match self.data(v).vectors[i] {
                    Some(end) if !end.locked() => jiggler.inc_jiggle_factor(),
                    Some(_) => {}
                    None => assert!(
                        !self.data(v).help_points[i],
                        "the jiggle of a help point bit with no help object (0x389bf0) comes with task G.7"
                    ),
                }
                continue;
            };
            if end.help.locked() {
                continue;
            }
            let g = self.bond_geometry(self.help_g_node(v, i));
            if matches!(
                g.kind,
                GeometryKind::SPLINE | GeometryKind::PARAMETRIC | GeometryKind::CONIC
            ) {
                let globals = self.bond_globals();
                let state = globals.view.state;
                let limits = g.spline_limits();
                let t = end.help.parameter(state, true);
                let value = crate::construct::spline_root::spline_jiggle_value(&g, t, jiggler.factor(), size, &globals);
                let tol = self.globals.resolutions.relative;
                if let Some(end) = self.data_mut(v).parameters[i].as_mut() {
                    let mapped = end.help.map_to_parametric_limits(value, limits, tol);
                    end.help.set_value(state, mapped);
                }
                jiggler.inc_jiggle_factor();
                continue;
            }
            assert!(
                matches!(g.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE),
                "DCM2_help_parameter::jiggle (0x61b850) of the geometry type {} comes with task B.3",
                g.kind.0
            );
            let globals = self.bond_globals();
            let (ctx, state) = (globals.view, globals.view.state);
            let factor = jiggler.factor();
            // An offset of an ellipse with no extension has the limits of its base (`DCM2_offset_curve::
            // parametric_limits`, 0x5d7e90), and the identity `mapped_parameter` (0x2745a0).
            let limits = ParametricLimits::ELLIPSE;
            let t = end.help.parameter(state, true);
            let first = if g.kind == GeometryKind::ELLIPSE {
                g.ellipse_evaluator(&ctx, t, true).first
            } else {
                g.offset_evaluator(&ctx, t, true, false).first
            };
            let mut len = first.length();
            if globals.accuracy > len {
                len = (limits.hi - limits.lo) * f64::from_bits(0x3F84_7AE1_47AE_147B);
            }
            let mut s = ((factor + 1.0) * f64::from_bits(0x3FFF_A890_7D10_4BFE)) * (size / len);
            // Only the type 3 maps the step into the range (the test of the type +24 of the geometry +64).
            if g.kind == GeometryKind::ELLIPSE && s > core::f64::consts::FRAC_PI_2 {
                s = super::patterns::map_into_range(s, 0.0, core::f64::consts::FRAC_PI_4);
            }
            let s = if 0.5 < factor { -s } else { s };
            let tol = self.globals.resolutions.relative;
            if let Some(end) = self.data_mut(v).parameters[i].as_mut() {
                let mapped = end.help.map_to_parametric_limits(s + t, limits, tol);
                end.help.set_value(state, mapped);
            }
            jiggler.inc_jiggle_factor();
        }
    }

    /// `DCM2_d_node::enquire_help_parameter(g)` (slot 197, 0x3fefd0): the help parameter of the d node `d` on `g`.
    /// O(1).
    ///
    /// Bit 2 of the flag word +296 gives 0.0. Else the end of the bond +120 (end 0), or its other end if `g` is the
    /// node at +264 (interpretation: the g node of the second bond), and `parameter_value` (0x389830):
    /// `parameter(true)` in the apply state of `DCM2_switch_to`. Refer to `System::variable_value` for that state.
    ///
    /// # Panics
    ///
    /// If the end has no help parameter: the original calls slot 4 of a null help object, or of a help vector (task
    /// G.7).
    #[must_use]
    pub fn enquire_help_parameter(&self, d: Id<DNode>, g: Id<GNode>) -> f64 {
        let node = &self.d_nodes[d];
        if node.flags & 4 != 0 {
            return 0.0;
        }
        let i = usize::from(g == self.bonds[node.bonds[1]].g_node);
        let Some(end) = node.data.parameters[i] else {
            panic!("enquire_help_parameter (0x3fefd0) of an end with no help parameter comes with task G.7")
        };
        end.help.parameter(self.globals.apply_state, true)
    }

    /// `DCM2_d_node::classify_help_point_type()` (0x40b020): the help point class (+280) of a d node with a help
    /// point. O(1).
    ///
    /// `help_point_combination` (0x40af20) orders the two geometry types (t1 ≤ t2) and counts the help points n. One
    /// help point gives 2 − (t2 & !4 == 2) for t1 = 0, t1 for t1 = 1 and t2 of 2 or 3, and 2 else. Two help points give
    /// 4 − (t1 = t2 = 2). The combination 0 gives the class 0. The combinations 2 and 4 give 3, and 3 gives 2. Then
    /// `DCM2_dm_like_minimum_distance` decides if the class becomes 0.
    ///
    /// The combination 1 is a point and a geometry of the type 2 or 6, or a line and a geometry of the type 2 or 3. It
    /// gives the class 0 for a point at the end of the bond +120 and the type 6 at the other end, or the opposite (the
    /// types are not in their order here). The other pairs give the class 1, and then the test of
    /// `DCM2_dm_like_minimum_distance`.
    ///
    /// The test `DCM2_dm_like_minimum_distance(g1, g2, root, data)` (0x391440) of a pair with a circle goes to
    /// [`crate::measure::help_root::circle_like_minimum_distance_with_help`] with the root +244. The other pairs go to
    /// [`crate::construct::ellipse::dm_like_minimum_distance`].
    ///
    /// # Panics
    ///
    /// For the panics of the two functions of the test.
    pub(crate) fn classify_help_point_type(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (k1, k2) = (
            self.geometry(self.bonds[h1].g_node).kind.0,
            self.geometry(self.bonds[h2].g_node).kind.0,
        );
        let class = match self.help_point_combination(d) {
            0 => 0,
            1 if (k1 == 0 && k2 == 6) || (k1 == 6 && k2 == 0) => 0,
            1 => 1,
            2 | 4 => 3,
            3 => 2,
            _ => self.d_nodes[d].help_point_class,
        };
        self.d_nodes[d].help_point_class = class;
        if class != 0 {
            // The geometries of the bond +120 and of its pair, the root +244, and the dimension data (slot 40).
            let (g1, g2) = (
                self.bond_geometry(self.bonds[h1].g_node),
                self.bond_geometry(self.bonds[h2].g_node),
            );
            let circle = |g: &crate::construct::geometry::BondGeometry| {
                matches!(g.kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
            };
            let data = self.d_nodes[d].data;
            let like = if circle(&g1) || circle(&g2) {
                let root = crate::measure::roots::CircleRoot(self.d_nodes[d].circle_roots[1]);
                crate::measure::help_root::circle_like_minimum_distance_with_help(
                    &g1,
                    &g2,
                    root,
                    &data,
                    &self.bond_globals(),
                )
            } else {
                crate::construct::ellipse::dm_like_minimum_distance(&g1, &g2, &data, &self.bond_globals())
            };
            if like {
                self.d_nodes[d].help_point_class = 0;
            }
        }
    }

    /// `DCM2_d_node::help_point_combination()` (0x40af20): the combination of the two geometry types (t1 ≤ t2) and
    /// the number n of help points of the dimension data (slot 40). Refer to [`Self::classify_help_point_type`] for
    /// the values. O(1).
    pub(crate) fn help_point_combination(&self, d: Id<DNode>) -> i32 {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (k1, k2) = (
            self.geometry(self.bonds[h1].g_node).kind.0,
            self.geometry(self.bonds[h2].g_node).kind.0,
        );
        let (t1, t2) = if k1 > k2 { (k2, k1) } else { (k1, k2) };
        match self.d_nodes[d].data.help_points.iter().filter(|&&on| on).count() {
            1 if t1 == 0 => 2 - i32::from(t2 & !4 == 2),
            1 if t1 == 1 && matches!(t2, 2 | 3) => 1,
            1 => 2,
            2 => 4 - i32::from(t1 == 2 && t2 == 2),
            _ => 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// A system with an ellipse 1, a point 2, a COINCIDENT 10 with the help parameter 0.5 on the ellipse, and a
    /// DISTANCE 11 with no help parameter.
    fn system() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([3.5, 1.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Distance, 1.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.5);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.app.take_log();
        (s, p, e)
    }

    #[test]
    fn inter_eq_current_copies_bit_0_of_each_dim_end_into_bit_1() {
        assert_eq!(
            [1, 0, 2, 3, 8, 9, 0xA].map(inter_eq_current_end_mask),
            [3, 0, 0, 3, 8, 0xB, 8]
        );
        let (mut s, p, e) = system();
        let d = s.add_d(AppPtr::from_addr(10), p, e).expect("a coincidence");
        let data = &mut s.d_nodes[d].data;
        data.parameters[1]
            .as_mut()
            .expect("the parameter end of the ellipse")
            .mask = 1;
        let mut vector = VectorEnd::new(GeometryKind::POINT).expect("the vector end of a point");
        vector.mask = 0x2;
        data.vectors[0] = Some(vector);
        s.d_inter_eq_current(d);
        let data = &s.d_nodes[d].data;
        assert_eq!(
            (data.parameters[1].map(|e| e.mask), data.vectors[0].map(|e| e.mask)),
            (Some(3), Some(0))
        );
    }

    #[test]
    fn encode_asks_the_ellipse_end_and_a_parameter_answer_gives_the_bit() {
        let (s, p, e) = system();
        let code = |s: &System<TestApp>, ad| s.ellipse_end_has_parameter(AppPtr::from_addr(ad), s.geometry(e).app);
        assert!(code(&s, 10));
        assert!(!code(&s, 11));
        assert_eq!(
            s.app.take_log(),
            [
                "ellipse_dimension_parameter(10, 1)",
                "ellipse_dimension_parameter(11, 1)"
            ]
        );
        assert!(s.new_parameter_end(ConstraintKind::COINCIDENT, e).is_some());
        assert!(s.new_parameter_end(ConstraintKind::COINCIDENT, p).is_none());
        assert!(
            s.new_parameter_end(ConstraintKind(25), e)
                .is_some_and(|end| end.help.unmapped)
        );
    }

    #[test]
    fn the_refreshes_write_the_parameter_of_the_application() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        assert_eq!(s.d_nodes[d].data.help_points, [false, true]);
        let v = VNode::D(d);
        s.initialise_dimension_ends(v, false);
        let base = |s: &System<TestApp>| s.d_nodes[d].data.parameters[1].expect("a help parameter").help.base;
        assert_eq!(base(&s), 0.5);
        s.app.help_parameters.borrow_mut().insert((10, 1), -0.5);
        s.update_cached_help_points(v);
        assert_eq!(base(&s), -0.5 + core::f64::consts::TAU);
        s.update_hp_cache(v, 1, true);
        let end = s.d_nodes[d].data.parameters[1].expect("a help parameter");
        assert_eq!(end.help.slots[0], 0.0);
        assert_eq!(end.help.reset_state, 2);
        // The encode, the initialise, the cache refresh, and the refresh with a2.
        assert_eq!(s.app.take_log().len(), 4);
        // With the bit 3 of +36, the cache refresh does not read the parameter.
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").mask |= 8;
        s.update_cached_help_points(v);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_output_sends_a_changed_parameter_and_the_query_gives_its_bits() {
        use crate::model::view::ApplyState;
        use crate::system::curves::HelpDimension;
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        let v = VNode::D(d);
        s.initialise_dimension_ends(v, false);
        s.app.take_log();
        // A solve writes its parameter into the slot of its state.
        let t = 0.447_416_581_628_674;
        s.globals.apply_state = ApplyState(2);
        s.d_nodes[d].data.parameters[1]
            .as_mut()
            .expect("an end")
            .help
            .set_value(ApplyState(2), t);
        s.output_help_points(s.main);
        assert_eq!(
            s.app.take_log(),
            [
                "ellipse_dimension_parameter(10, 1)".to_string(),
                format!("dimension_parameter_update({t}, 10, 1)")
            ]
        );
        s.globals.apply_state = ApplyState(0);
        assert_eq!(s.help_parameter(e, HelpDimension::D(d)).to_bits(), t.to_bits());
        // The application has the new parameter, thus a second output in the state 0 sends no update. In the state 2,
        // the slot of the first solve stays, and the parameter changes again.
        s.output_help_points(s.main);
        assert_eq!(s.app.take_log(), ["ellipse_dimension_parameter(10, 1)"]);
        s.globals.apply_state = ApplyState(2);
        s.output_help_points(s.main);
        assert_eq!(s.app.take_log().len(), 2);
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").help.slots[2] = 0.0;
        s.output_help_points(s.main);
        assert_eq!(s.app.take_log(), ["ellipse_dimension_parameter(10, 1)"]);
        // Bit 2 of +296 gives 0.0.
        s.d_nodes[d].flags |= 4;
        assert_eq!(s.help_parameter(e, HelpDimension::D(d)), 0.0);
    }

    #[test]
    fn help_parameters_give_the_value_of_each_help_object_and_the_result_0() {
        use crate::system::curves::HelpDimension;
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        s.initialise_dimension_ends(VNode::D(d), false);
        s.app.take_log();
        // The point end has no help object: the original copies an unset stack value.
        assert_eq!(s.help_parameters(HelpDimension::D(d)), (0, [None, Some(0.5)]));
        // The port gives that end the defined value 0.0.
        assert_eq!(s.defined_help_parameters(HelpDimension::D(d)), (0, [0.0, 0.5]));
        // A help vector gives 0.0 (0x619b50), and no callback occurs.
        s.d_nodes[d].data.vectors[0] = VectorEnd::new(GeometryKind::POINT);
        assert_eq!(s.help_parameters(HelpDimension::D(d)), (0, [Some(0.0), Some(0.5)]));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    #[should_panic(
        expected = "DCM2_dimension_data::initialise (0x384ae0) of a help parameter or a help vector in DCM2_v_node"
    )]
    fn the_initialise_of_a_d_node_with_a_help_parameter_stops() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        s.initialise_d_node(d);
    }

    #[test]
    #[should_panic(expected = "enquire_help_parameter (0x3fefd0) of an end with no help parameter")]
    fn the_query_on_the_end_with_no_help_parameter_stops() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        let _ = s.help_parameter(p, crate::system::curves::HelpDimension::D(d));
    }

    #[test]
    fn the_initialise_of_initialise_nodes_refreshes_the_help_parameter_and_the_box_holds_the_major_radius() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        s.app.take_log();
        s.initialise_d_node_with(d, Some(false));
        assert_eq!(s.app.take_log(), ["ellipse_dimension_parameter(10, 1)"]);
        // With a2 = true, the parameter is not read.
        s.initialise_d_node_with(d, Some(true));
        assert!(s.app.take_log().is_empty());
        // The box of the ellipse (0, 0), a = 3, b = 2: (−3, −3) to (3, 3). The count of the ellipses is +16.
        let mut b = crate::system::prepare::Box2::UNSET;
        s.box_node(e, &mut b);
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax, b.set), (-3.0, 3.0, -3.0, 3.0, true));
        let mut counts = crate::system::prepare::GlobalData::default();
        counts.count_geometry(s.geometry(e).kind);
        assert_eq!(counts.ellipses, 1);
    }

    #[test]
    fn the_jiggle_moves_the_parameter_along_the_tangent_and_increments_the_factor() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        s.initialise_dimension_ends(VNode::D(d), false);
        let mut jiggler = crate::system::jiggle::Jiggler::new(11);
        let size = 0.01;
        s.jiggle_help_points(d, &mut jiggler, size);
        // At t = 0.5: |P′| = |(−3 sin t, 2 cos t)|, and the factor 1/11 is not more than 0.5, thus a positive step.
        let len = d3u::geom::Vec2::new(-3.0 * d3u::maths::sin(0.5), 2.0 * d3u::maths::cos(0.5)).length();
        let step = ((1.0 / 11.0 + 1.0) * 1.978_653_42) * (size / len);
        let end = s.d_nodes[d].data.parameters[1].expect("an end");
        assert!((end.help.slots[0] - step).abs() < 1.0e-15);
        assert_eq!((end.help.reset_state, jiggler.numerator), (2, 2));
        // A locked parameter does not move, and the factor stays.
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").help.dword_28 = 1;
        s.jiggle_help_points(d, &mut jiggler, size);
        assert_eq!(jiggler.numerator, 2);
    }

    #[test]
    fn the_jiggle_of_b3_point_ellipse_distance_gives_the_bits_of_the_original() {
        // Measured with gdb at 0x61b850: the factor 0.2, the size 0x3F41F2A13C62D573, the state 5, and the base 1.2.
        // The next projection starts at 0x3FF33511F144B864.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([1.0, 0.5], [0.6, 0.8], 3.0, 1.5));
        app.shapes.insert(2, Shape::Point([0.0, 3.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        app.help_parameters.borrow_mut().insert((10, 1), 1.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::DISTANCE);
        s.initialise_dimension_ends(VNode::D(d), false);
        let state = crate::model::view::ApplyState(5);
        s.globals.apply_state = state;
        let mut jiggler = crate::system::jiggle::Jiggler::new(10);
        jiggler.numerator = 2;
        s.jiggle_help_points(d, &mut jiggler, f64::from_bits(0x3F41_F2A1_3C62_D573));
        let end = s.d_nodes[d].data.parameters[1].expect("an end");
        assert_eq!(end.help.parameter(state, true).to_bits(), 0x3FF3_3511_F144_B864);
    }

    #[test]
    fn the_accuracy_of_an_ellipse_is_the_relative_tolerance_of_its_period() {
        let tau = core::f64::consts::TAU;
        assert_eq!(ParametricLimits::ELLIPSE.accuracy(2.0), 2.0 * tau);
        let limits = ParametricLimits {
            limited: true,
            hi: 1.0,
            lo: -3.0,
        };
        assert_eq!(limits.accuracy(0.5), 0.5 * 4.0);
    }

    #[test]
    fn a_help_parameter_at_the_near_point_gives_the_class_0() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        s.initialise_dimension_ends(VNode::D(d), false);
        s.app.take_log();
        // The point (3.5, 1) and the help parameter 0.5 relax to the near point of the point: the class 3 becomes 0.
        s.classify_help_point_type(d);
        assert_eq!(s.d_nodes[d].help_point_class, 0);
        // A help parameter at the other side of the ellipse gives a different turning point: the class stays 3.
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").help.base = 3.5;
        s.classify_help_point_type(d);
        assert_eq!(s.d_nodes[d].help_point_class, 3);
        assert!(s.app.take_log().is_empty());
    }

    /// A system with the point 9 (−0.5, 1.1), the circle 2 ((0.3, 1.1), 0.8), and a COINCIDENT 10 with the help point
    /// (−0.5, 1.1) on the circle: the step 24 of `x2_comsol_circles`.
    fn circle_system() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(9, Shape::Point([-0.5, 1.1]));
        app.shapes.insert(2, Shape::Circle([0.3, 1.1], 0.8));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimension_points.borrow_mut().insert((10, 2), [-0.5, 1.1]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(9)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.app.take_log();
        (s, p, c)
    }

    #[test]
    fn add_d_of_a_point_and_a_circle_with_a_help_point_reads_it_three_times() {
        let (mut s, p, c) = circle_system();
        let d = s.add_d(AppPtr::from_addr(10), p, c).expect("a d node");
        let log = s.app.take_log();
        assert_eq!(log.iter().filter(|e| *e == "dimension_point(10, 2)").count(), 3);
        assert_eq!(log[0], "dimension_type(10)");
        let node = &s.d_nodes[d];
        assert_eq!(node.data.help_points, [false, true]);
        assert_eq!((node.data.parameters, node.data.vectors[0]), ([None, None], None));
        let end = node.data.vectors[1].expect("a help vector");
        assert_eq!(end.help.base, d3u::geom::Vec2::new(-0.5, 1.1));
        assert_eq!((end.reset_state, end.status, end.mask), (3, 0, 0));
        // Measured with gdb at 0x2b7346: the root 79. The signs s2 = s3 give the class 0.
        assert_eq!(node.circle_roots, [79, 79]);
        assert_eq!(node.help_point_class, 0);
    }

    #[test]
    fn the_refresh_with_a2_writes_slot_0_of_the_help_vector() {
        let (mut s, p, c) = circle_system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, c, ConstraintKind::COINCIDENT);
        let v = VNode::D(d);
        s.initialise_dimension_ends(v, false);
        s.app.dimension_points.borrow_mut().insert((10, 2), [-0.5, 1.5]);
        s.globals.apply_state = ApplyState(5);
        s.update_hp_cache(v, 1, true);
        let end = s.d_nodes[d].data.vectors[1].expect("a help vector");
        assert_eq!(end.help.slots[0], d3u::geom::Vec2::new(0.0, 1.5 - 1.1));
        assert_eq!((end.help.slots[2], end.reset_state), (d3u::geom::Vec2::ZERO, 2));
        // A locked vector does not change with a2, and bit 3 of +36 stops each refresh.
        s.d_nodes[d].data.vectors[1].as_mut().expect("an end").dword_28 = 1;
        s.app.take_log();
        s.update_hp_cache(v, 1, true);
        assert!(s.app.take_log().is_empty());
        s.d_nodes[d].data.vectors[1].as_mut().expect("an end").mask |= 8;
        s.update_cached_help_points(v);
        assert!(s.app.take_log().is_empty());
        // The jiggle of a locked vector does not increment the factor.
        let mut jiggler = crate::system::jiggle::Jiggler::new(11);
        s.jiggle_help_points(d, &mut jiggler, 0.01);
        assert_eq!(jiggler.numerator, 1);
        s.d_nodes[d].data.vectors[1].as_mut().expect("an end").dword_28 = 0;
        s.jiggle_help_points(d, &mut jiggler, 0.01);
        assert_eq!(jiggler.numerator, 2);
    }

    #[test]
    #[should_panic(expected = "\"dimension_point should return DCM_TRUE and a position\" of frustum_dimension_point")]
    fn a_help_point_with_no_answer_stops() {
        let (mut s, p, c) = circle_system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, c, ConstraintKind::COINCIDENT);
        s.app.dimension_points.borrow_mut().clear();
        s.initialise_dimension_ends(VNode::D(d), false);
    }

    #[test]
    fn no_help_point_gives_the_class_0() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(11), p, e, ConstraintKind::DISTANCE);
        s.d_nodes[d].help_point_class = 3;
        s.classify_help_point_type(d);
        assert_eq!(s.d_nodes[d].help_point_class, 0);
    }
}
