//! The help parameters of a `DCM2_single_geometry_dimension_data` (0x90 bytes, constructor 0x383ff0, vtable
//! 0xdb6358): the dimension data of a d node with its two ends on one geometry (a CURVE_LENGTH, and an equal
//! derivative of one curve).
//!
//! The two ends are on the same geometry, thus the class reads the two help parameters with one callback,
//! `dimension_parameters` (`DCM2_frustum_wrapper::dimension_parameters`, 0x55f7d0), where the base class reads each end
//! with `dimension_parameter` or `ellipse_dimension_parameter`. The slots of the class are:
//!
//! - slot 1 `update_hp_cache(end, a2)` (0x37fea0): [`System::single_update_hp_cache`]
//! - slot 6 `single_geometry` (0x388eb0): 1, which [`crate::model::dimension::DimensionData::single_geometry`] gives
//! - slots 13 and 14 `output_help_point_status` (0x37fc80) and `output` (0x3800b0): [`System::single_output`]
//! - slot 15 `help_parameter` (0x37fbe0): with the manager globals byte +146 clear (the port), slot 4 of the help
//!   object, as the base class
//! - slot 16 `enquire_help_point` (0x37f540): 0
//! - slot 17 `reset_help_points(a1, a2)` (0x386f20): [`System::single_reset_help_points`]
//! - slot 18 `update_parameters(a1, a2)` (0x383270): [`System::single_update_parameters`]
//! - slot 19 `update_cached_help_points` (0x383190): [`System::single_update_cached_help_points`]
//! - slot 20 `reset_all_locked_help` (0x3833f0): [`System::single_reset_all_locked_help`]
//! - slot 21 `reset_locked_help(a1)` (0x3835c0): [`System::single_reset_locked_help`]
//! - `update_my_hp_cache(a1, option)` (0x386c40, no slot): [`System::single_update_my_hp_cache`].
//!
//! Each end of the port has a help parameter: [`System::new_single_geometry_d_node`] stops for a geometry with no help
//! parameter.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::help_parameter::{ParameterEnd, ParametricLimits};

/// The option of `update_my_hp_cache` (`DCM2_dd_end_option`, 0x386c40): the ends that the function refreshes.
///
/// The original also has the options 1 (only the locked ends), 3 (only the end 0), and 4 (only the end 1). Their
/// callers are in the parts of the curve length d node that have no port, thus the port has only these two.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EndOption {
    /// 2: only the ends that are not locked (+28 and +32 of the help object are not 1)
    Unlocked,
    /// 0 and the values more than 4: the two ends
    Both,
}

impl EndOption {
    /// Return `true` if the option selects an end with the locked state `locked`.
    const fn selects(self, locked: bool) -> bool {
        match self {
            Self::Unlocked => !locked,
            Self::Both => true,
        }
    }
}

impl<F: Application> System<F> {
    /// Return the help parameter end `i` of the single geometry data of `d`.
    ///
    /// # Panics
    ///
    /// If the end has no help parameter: [`System::new_single_geometry_d_node`] makes no such data.
    fn single_end(&self, d: Id<DNode>, i: usize) -> ParameterEnd {
        self.d_nodes[d].data.parameters[i]
            .expect("each end of a single geometry dimension data of the port has a help parameter")
    }

    /// Return the help parameter end `i` of the single geometry data of `d` for a change.
    fn single_end_mut(&mut self, d: Id<DNode>, i: usize) -> &mut ParameterEnd {
        self.d_nodes[d].data.parameters[i]
            .as_mut()
            .expect("each end of a single geometry dimension data of the port has a help parameter")
    }

    /// Return the g node of the geometry of the two ends of `d` (the end +16 of the dim end +32): the g node of the
    /// first bond, or the curve (+312) of a `DCM2_t_d_node`, whose bonds are on two t nodes.
    fn single_g_node(&self, d: Id<DNode>) -> Id<GNode> {
        let node = &self.d_nodes[d];
        match (&node.t_d, node.extra[0]) {
            (Some(_), Some(curve)) => curve,
            _ => self.bonds[node.bonds[0]].g_node,
        }
    }

    /// The parametric limits of the help parameter on the g node `g`: an ellipse has no limits and the period 2π, and
    /// a parametric curve has slot 66 ([`System::curve_limits`]). O(1).
    pub(crate) fn help_slot_limits(&self, g: Id<GNode>) -> ParametricLimits {
        if self.geometry(g).kind.0 & !16 == 3 {
            ParametricLimits::ELLIPSE
        } else {
            self.curve_limits(g)
        }
    }

    /// `DCM2_frustum_wrapper::dimension_parameters(data, g, values)` (0x55f7d0) of the single geometry data of `d`: the
    /// callback `dimension_parameters` of the application pointer of the data (+24), unless bit 0x20 of the flags
    /// (+120) is set. `DCM2_external_to_internal_parameter_conversion` (0x5c8c70) changes the two values only with the
    /// PGM object at the manager globals +344, which the port does not have. O(r) in the deferred reads.
    ///
    /// # Panics
    ///
    /// For the bit 0x20 of the flags (the PGM frustum, task B.3).
    fn single_dimension_parameters(&mut self, d: Id<DNode>) -> [f64; 2] {
        assert!(
            self.d_nodes[d].data.flags & flags::VALUE_ARGUMENT == 0,
            "the PGM frustum of DCM2_frustum_wrapper::dimension_parameters (0x55f7d0) comes with task B.3"
        );
        self.send_frustum_reads();
        self.app.dimension_parameters(self.d_nodes[d].app)
    }

    /// Slot 8 (`new_parameter`) of the help parameter of the end `i` of `d` with the value `t`. O(1).
    fn single_new_parameter(&mut self, d: Id<DNode>, i: usize, t: f64) {
        let limits = self.help_slot_limits(self.single_g_node(d));
        let tol = self.globals.resolutions.relative;
        self.single_end_mut(d, i).help.new_parameter(t, limits, tol);
    }

    /// Slot 15 (`map_to_parametric_limits`) and then slot 30 (`set_value`) of the help parameter of the end `i` of `d`
    /// with the value `t`. O(1).
    fn single_set_mapped_value(&mut self, d: Id<DNode>, i: usize, t: f64) {
        let limits = self.help_slot_limits(self.single_g_node(d));
        let tol = self.globals.resolutions.relative;
        let state = self.globals.apply_state;
        let help = &mut self.single_end_mut(d, i).help;
        let t = help.map_to_parametric_limits(t, limits, tol);
        help.set_value(state, t);
    }

    /// `DCM2_help_point::store_in_cache` (0x61c460) of the help objects of the two ends of `d`, end 0 first. O(1).
    fn single_store_in_cache(&mut self, d: Id<DNode>) {
        if self.pgm.positions.is_some() {
            self.store_help_in_cache(d, 0);
            self.store_help_in_cache(d, 1);
        }
    }

    /// `DCM2_single_geometry_dimension_data::update_my_hp_cache(a1, option)` (0x386c40) of the data of `d`. O(1), and
    /// one callback.
    ///
    /// With no application pointer (+24), or with bit 3 of +36 set on the two ends, nothing changes. An end
    /// refreshes if bit 3 of its +36 is clear and `option` selects it ([`EndOption`]). With no such end, nothing
    /// changes. Else one `dimension_parameters` gives the two values. Each refreshed end, end 0 first, gets slot 15 and
    /// slot 30 (`set_value` of the mapped value) for `a1`, else slot 8 (`new_parameter`). Then `store_in_cache` of the
    /// two ends.
    pub(crate) fn single_update_my_hp_cache(&mut self, d: Id<DNode>, a1: bool, option: EndOption) {
        if self.d_nodes[d].app.is_null() {
            return;
        }
        let ends = [self.single_end(d, 0), self.single_end(d, 1)];
        let refresh = ends.map(|end| end.mask & 8 == 0 && option.selects(end.help.locked()));
        if refresh == [false, false] {
            return;
        }
        let values = self.single_dimension_parameters(d);
        for i in 0..2 {
            if !refresh[i] {
                continue;
            }
            if a1 {
                self.single_set_mapped_value(d, i, values[i]);
            } else {
                self.single_new_parameter(d, i, values[i]);
            }
        }
        self.single_store_in_cache(d);
    }

    /// `DCM2_single_geometry_dimension_data::update_cached_help_points()` (slot 19, 0x383190). O(1), and one callback.
    ///
    /// With an application pointer and an end with bit 3 of +36 clear: one `dimension_parameters`, then slot 8
    /// (`new_parameter`) of each end with the bit clear, end 0 first, and `store_in_cache` of the two ends. The locked
    /// state of the help objects has no effect here.
    pub(crate) fn single_update_cached_help_points(&mut self, d: Id<DNode>) {
        self.single_update_my_hp_cache(d, false, EndOption::Both);
    }

    /// `DCM2_single_geometry_dimension_data::update_hp_cache(end, a2)` (slot 1, 0x37fea0) of the end `i` of `d`. O(1),
    /// and one callback.
    ///
    /// With an application pointer, bit 3 of +36 clear, and (`a2` false or the help object not locked): one
    /// `dimension_parameters`, then the value of the end goes into slot 15 and slot 30 for `a2`, else into slot 8.
    /// Then `store_in_cache` of the help object of that end only.
    pub(crate) fn single_update_hp_cache(&mut self, d: Id<DNode>, i: usize, a2: bool) {
        let end = self.single_end(d, i);
        if self.d_nodes[d].app.is_null() || end.mask & 8 != 0 || (a2 && end.help.locked()) {
            return;
        }
        let values = self.single_dimension_parameters(d);
        if a2 {
            self.single_set_mapped_value(d, i, values[i]);
        } else {
            self.single_new_parameter(d, i, values[i]);
        }
        if self.pgm.positions.is_some() {
            self.store_help_in_cache(d, i);
        }
    }

    /// `DCM2_single_geometry_dimension_data::reset_help_points(a1, a2)` (slot 17, 0x386f20) of the data of `d`. O(1),
    /// and a maximum of one callback.
    ///
    /// 1. `DCM2_dim_end::reset_hp` (0x389a70) of end 0, then of end 1: +32 of the help object is 0. If +28 is not 1,
    ///    slot 23 (`reset_for_compute`) of the help object, and bit 0 of +36 clears.
    /// 2. If end 0 is not locked and `a2` is `false`, or end 0 is locked, end 1 is not locked, and `a2` is `false`:
    ///    if `a1` is `true` or the apply state is not 4, 5, 8, or 13 (the mask 8496, an unsigned compare),
    ///    [`Self::single_update_my_hp_cache`] with `false` and [`EndOption::Unlocked`].
    pub(crate) fn single_reset_help_points(&mut self, d: Id<DNode>, a1: bool, a2: bool) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        for i in 0..2 {
            let end = self.single_end_mut(d, i);
            end.help.dword_32 = 0;
            if end.help.dword_28 != 1 {
                end.help.reset_for_compute(state, undone);
                end.mask &= !1;
            }
        }
        let locked = [0, 1].map(|i| self.single_end(d, i).help.locked());
        if a2 || (locked[0] && locked[1]) {
            return;
        }
        let composed = u32::try_from(state.0).is_ok_and(|s| s <= 13 && (8496_u64 >> s) & 1 == 1);
        if a1 || !composed {
            self.single_update_my_hp_cache(d, false, EndOption::Unlocked);
        }
    }

    /// `DCM2_single_geometry_dimension_data::update_parameters(a1, a2)` (slot 18, 0x383270) of the data of `d`. O(1),
    /// and a maximum of one callback.
    ///
    /// With `a1` true, only a geometry of the types 4 thru 6 continues. With an application pointer and an end with
    /// bit 3 of +36 clear: one `dimension_parameters`. Each end with the bit clear, end 0 first, gets slot 15 and slot
    /// 30 for `a2`, else slot 8. Then `store_in_cache` of the two ends.
    pub(crate) fn single_update_parameters(&mut self, d: Id<DNode>, a1: bool, a2: bool) {
        let kind = self.geometry(self.single_g_node(d)).kind.0;
        if a1 && !(4..=6).contains(&kind) {
            return;
        }
        if self.d_nodes[d].app.is_null() {
            return;
        }
        let skip = [0, 1].map(|i| self.single_end(d, i).mask & 8 != 0);
        if skip == [true, true] {
            return;
        }
        let values = self.single_dimension_parameters(d);
        for i in 0..2 {
            if skip[i] {
                continue;
            }
            if a2 {
                self.single_set_mapped_value(d, i, values[i]);
            } else {
                self.single_new_parameter(d, i, values[i]);
            }
        }
        self.single_store_in_cache(d);
    }

    /// `DCM2_single_geometry_dimension_data::reset_all_locked_help()` (slot 20, 0x3833f0) of the data of `d`. O(1),
    /// and a maximum of one callback.
    ///
    /// With an application pointer: each locked end with bit 3 of +36 clear refreshes. With such an end, one
    /// `dimension_parameters`, slot 8 (`new_parameter`) of each such end, end 0 first, and `store_in_cache` of the two
    /// ends. Then each locked end gets bit 0 of +36.
    pub(crate) fn single_reset_all_locked_help(&mut self, d: Id<DNode>) {
        let ends = [self.single_end(d, 0), self.single_end(d, 1)];
        let refresh = [0, 1].map(|i| ends[i].mask & 8 == 0 && ends[i].help.locked());
        if !self.d_nodes[d].app.is_null() && refresh != [false, false] {
            let values = self.single_dimension_parameters(d);
            for i in 0..2 {
                if refresh[i] {
                    self.single_new_parameter(d, i, values[i]);
                }
            }
            self.single_store_in_cache(d);
        }
        for i in 0..2 {
            let end = self.single_end_mut(d, i);
            if end.help.locked() {
                end.mask |= 1;
            }
        }
    }

    /// `DCM2_single_geometry_dimension_data::reset_locked_help(a1)` (slot 21, 0x3835c0) of the data of `d`: the end 0
    /// for `a1`, else the end 1. O(1), and a maximum of one callback.
    ///
    /// An end that is not locked does not change. With an application pointer and bit 3 of +36 clear: one
    /// `dimension_parameters`, slot 8 (`new_parameter`) of the end with its value, and `store_in_cache` of the two
    /// ends. Then the end gets bit 0 of +36.
    pub(crate) fn single_reset_locked_help(&mut self, d: Id<DNode>, a1: bool) {
        let i = usize::from(!a1);
        let end = self.single_end(d, i);
        if !end.help.locked() {
            return;
        }
        if !self.d_nodes[d].app.is_null() && end.mask & 8 == 0 {
            let values = self.single_dimension_parameters(d);
            self.single_new_parameter(d, i, values[i]);
            self.single_store_in_cache(d);
        }
        self.single_end_mut(d, i).mask |= 1;
    }

    /// `DCM2_single_geometry_dimension_data::output()` (slot 14, 0x3800b0) of the data of `d` after an evaluation.
    /// O(1), and a maximum of two callbacks.
    ///
    /// 1. If bit 3 of the flags (+120) is set, nothing changes. The port does not keep that bit (refer to
    ///    [`System::output_help_points`]).
    /// 2. The two help objects, end 0 first: +32 = 0 and `set_parametric_end(0)` (slot 14). The values are
    ///    `parameter(true)` (slot 4) of the two help objects.
    /// 3. Unless option 1038200 is on (the manager globals byte +32 is 0 in the port),
    ///    `output_help_point_status` (0x37fc80): one `dimension_parameters`. A geometry with no limits (slot 66 gives
    ///    0) maps the two values with slot 15 of the help objects. The result is `true` if |t0 − h0| is not at most the
    ///    parameter accuracy of the geometry (slot 187), or if |t1 − h1| is more than it. With `true`,
    ///    `dimension_parameters_update` with the two values of step 2.
    /// 4. `update_some_caches_post_evaluation` (0x5a6a10) is true in the port: slot 6 (`new_value`) of each help object
    ///    with itself, thus the base gets `parameter(true)`.
    pub(crate) fn single_output(&mut self, d: Id<DNode>) {
        let state = self.globals.apply_state;
        for i in 0..2 {
            let end = self.single_end_mut(d, i);
            end.help.dword_32 = 0;
            end.help.parametric_end = 0;
        }
        let helps = [self.single_end(d, 0).help, self.single_end(d, 1).help];
        let current = helps.map(|h| h.parameter(state, true));
        if !self.globals.options.flag(crate::options::keys::VTK_FRUSTUM_MODE) {
            let mut values = self.single_dimension_parameters(d);
            let limits = self.help_slot_limits(self.single_g_node(d));
            let tol = self.globals.resolutions.relative;
            if !limits.limited {
                values = [0, 1].map(|i| helps[i].map_to_parametric_limits(values[i], limits, tol));
            }
            let accuracy = limits.accuracy(tol);
            #[allow(clippy::neg_cmp_op_on_partial_ord)]
            let changed = !((values[0] - current[0]).abs() <= accuracy) || (values[1] - current[1]).abs() > accuracy;
            if changed {
                let ad = self.d_nodes[d].app;
                self.app.dimension_parameters_update(ad, current);
            }
        }
        for i in 0..2 {
            let help = &mut self.single_end_mut(d, i).help;
            help.base = help.parameter(state, true);
        }
    }
}
