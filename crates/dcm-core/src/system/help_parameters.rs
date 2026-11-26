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
use crate::model::kinds::{ConstraintKind, GeometryKind};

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

    /// Return the g node of the end `i` of a v node: the bond +120 (0) or its pair (1) of a d node.
    ///
    /// # Panics
    ///
    /// For an r node (a CURVE_LENGTH with a help parameter, task B.3).
    fn end_g_node(&self, v: VNode, i: usize) -> Id<GNode> {
        match v {
            VNode::D(d) => self.bonds[self.d_nodes[d].bonds[i]].g_node,
            VNode::R(_) => panic!("the help parameter of an r node (CURVE_LENGTH) comes with task B.3"),
        }
    }

    /// The help parameter part of `DCM2_dimension_data::initialise(a1, a2)` (0x384ae0) after the roots: slot 17
    /// (`reset_help_points(true, a2)`, 0x37fe20) on the two ends, then `DCM2_dim_end::initialise` (0x3892f0) on the
    /// two ends. O(1).
    ///
    /// `DCM2_dim_end::reset_help_points(true, a2)` (0x3899b0) of a parameter end: +32 of the help object = 0. If +28
    /// is not 1: `reset_for_compute`, bit 0 of +36 clears, and if the parameter is not locked and `a2` is `false`, the
    /// refresh `update_hp_cache(end, false)` runs (the argument `a1` = `true` passes the state test).
    ///
    /// # Panics
    ///
    /// For an end with a help vector (task G.7).
    pub(crate) fn initialise_dimension_ends(&mut self, v: VNode, a2: bool) {
        for i in 0..2 {
            self.reset_end_help_points(v, i, true, a2);
        }
        for end in self.data_mut(v).parameters.iter_mut().flatten() {
            end.initialise();
        }
    }

    /// `DCM2_dim_end::reset_help_points(a1, a2)` (0x3899b0) of the end `i` of `v`. O(1).
    ///
    /// 1. +32 of the help object becomes 0. A help object with +28 = 1 has no other change.
    /// 2. Slot 23 ([`crate::model::help_parameter::HelpParameter::reset_for_compute`]) in the apply-transforms state,
    ///    and bit 0 of the end +36 clears.
    /// 3. If `a2` is `false`, and `a1` is `true` or the state is not 4, 5, 8, or 13 (the mask 8496, an unsigned
    ///    compare): slot 1 of the dimension data, `update_hp_cache(end, !a1)` ([`Self::update_hp_cache`]), unless bit
    ///    3 of +36 is set. After step 1, +28 and +32 are not 1, thus the locked tests of the original pass.
    ///
    /// # Panics
    ///
    /// For an end with a help vector (task G.7), and for the stops of [`Self::update_hp_cache`].
    pub(crate) fn reset_end_help_points(&mut self, v: VNode, i: usize, a1: bool, a2: bool) {
        let Some(mut end) = self.data(v).parameters[i] else {
            assert!(
                !self.data(v).help_points[i],
                "reset_help_points (0x3899b0) of a help vector comes with task G.7"
            );
            return;
        };
        end.help.dword_32 = 0;
        if end.help.dword_28 == 1 {
            self.data_mut(v).parameters[i] = Some(end);
            return;
        }
        end.help.reset_for_compute(self.globals.apply_state);
        end.mask &= !1;
        self.data_mut(v).parameters[i] = Some(end);
        let state = self.globals.apply_state.0;
        let composed = u32::try_from(state).is_ok_and(|s| s <= 13 && (8496_u64 >> s) & 1 == 1);
        if !a2 && (a1 || !composed) && end.mask & 8 == 0 {
            self.update_hp_cache(v, i, !a1);
        }
    }

    /// `DCM2_dimension_data::reset_all_locked_help()` (slot 20, 0x37ffc0): `DCM2_dim_end::reset_locked_help`
    /// (0x389b40) on end 0, then end 1. O(1).
    ///
    /// An end whose help object has +28 or +32 equal to 1 calls `update_hp_cache(end, byte +371 of the geometry)` and
    /// sets bit 0 of +36. The other ends do not change.
    ///
    /// # Panics
    ///
    /// For a locked help parameter: the port does not keep the geometry byte +371 (task B.3).
    pub(crate) fn reset_all_locked_help(&self, v: VNode) {
        for end in self.data(v).parameters.iter().flatten() {
            assert!(
                !end.help.locked(),
                "DCM2_dim_end::reset_locked_help (0x389b40) of a locked help parameter reads the geometry byte +371: \
                 task B.3"
            );
        }
    }

    /// `DCM2_dimension_data::update_cached_help_points()` (slot 19, 0x37fe70), which
    /// `DCM2_dimension_data::update_cache` (0x385740) calls first if option 10140 is on:
    /// `DCM2_dim_end::update_my_hp_cache(false)` (0x389af0) on the two ends. O(1).
    ///
    /// # Panics
    ///
    /// For an end with a help vector (`update_hp_cache` of a help point, task G.7).
    pub(crate) fn update_cached_help_points(&mut self, v: VNode) {
        if !self.globals.options.flag(INCREMENTAL_HP_UPDATE) {
            return;
        }
        for i in 0..2 {
            match self.data(v).parameters[i] {
                Some(end) if end.mask & 8 == 0 => self.update_hp_cache(v, i, false),
                Some(_) => {}
                None => assert!(
                    !self.data(v).help_points[i],
                    "the refresh of a help point (update_hp_cache) comes with task G.7"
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
    /// The positions cache (manager globals +360) is null in the port (interpretation, not measured), thus
    /// `store_in_cache` has no effect.
    ///
    /// # Panics
    ///
    /// For an internal source (data +136, task B.2), a geometry with `requires_parameter` (a spline or a curve, task
    /// B.3), the PGM frustum (data +120 bit 0x20), and the answer `DCM_ELLIPSE_PARAMETER_VECTOR`, which computes the
    /// parameter from `dimension_point` (task B.3).
    /// A geometry with `requires_parameter` goes to `System::update_curve_hp_cache` before these stops.
    pub(crate) fn update_hp_cache(&mut self, v: VNode, i: usize, a2: bool) {
        let data = self.data(v);
        let Some(end) = data.parameters[i] else {
            panic!("update_hp_cache (0x386960) of an end with no help parameter comes with task G.7")
        };
        if end.mask & 8 != 0 || (a2 && end.help.locked()) {
            return;
        }
        assert!(
            data.internal_source.is_none(),
            "update_hp_cache (0x386960) with an internal source (+136) comes with task B.2"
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
            data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0,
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

    /// `DCM2_dim_end::output()` (0x389650) of the help parameter end `i` of `v` after an evaluation. O(1).
    ///
    /// +32 of the help object = 0, and `set_parametric_end(0)` (slot 14). Unless option 1038200 is on (the manager
    /// globals byte +32 is 0 in the port), `output_help_point_status` (0x389420) compares the parameter of the
    /// application (`ellipse_dimension_parameter`) with `parameter(true)` of the help object. The two values go into
    /// the period first, unless the geometry has limits or the parameter is unmapped. A difference more than the
    /// parameter accuracy of the geometry ([`ParametricLimits::accuracy`]) sends `dimension_parameter_update` with
    /// `parameter(true)` (`frustum_output_dimension_parameter`, 0x385fc0). Then `update_some_caches_post_evaluation`
    /// (0x5a6a10, the bytes +254 set and +32 clear, measured) runs slot 6 (`new_value`): the base gets
    /// `parameter(true)`.
    ///
    /// # Panics
    ///
    /// For an end with no help parameter (task G.7), an internal source (task B.2), and the paths of
    /// [`Self::update_hp_cache`] that come with task B.3 (a spline, the PGM frustum, and the answer `VECTOR`).
    pub(crate) fn output_parameter_end(&mut self, v: VNode, i: usize) {
        let state = self.globals.apply_state;
        let Some(end) = self.data_mut(v).parameters[i].as_mut() else {
            panic!("DCM2_dim_end::output (0x389650) of a help point comes with task G.7")
        };
        end.help.dword_32 = 0;
        end.help.parametric_end = 0;
        let help = end.help;
        if !self.globals.options.flag(crate::options::keys::VTK_FRUSTUM_MODE) {
            let data = self.data(v);
            assert!(
                data.internal_source.is_none(),
                "output_help_point_status (0x389420) with an internal source (+136) comes with task B.2"
            );
            assert!(
                data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0,
                "the PGM frustum of ellipse_dimension_parameter (0x55fe50) comes with task B.3"
            );
            let g = self.end_g_node(v, i);
            let geometry = self.geometry(g);
            assert!(
                is_ellipse_type(geometry.kind) && !in_mask(geometry.kind, PARAMETER_TYPES),
                "output_help_point_status (0x389420) of a help parameter on the type {} comes with task B.3",
                geometry.kind.0
            );
            let g_app = geometry.app;
            let ad = match v {
                VNode::D(d) => self.d_nodes[d].app,
                VNode::R(r) => self.r_nodes[r].app,
            };
            let (answer, app_t) = self.app.ellipse_dimension_parameter(ad, g_app);
            assert!(
                answer.0 != 1,
                "the VECTOR answer of ellipse_dimension_parameter in output_help_point_status (0x389420) comes with \
                 task B.3"
            );
            let limits = ParametricLimits::ELLIPSE;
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
    /// outputs its end 0, then its end 1 (`DCM2_dimension_data::output`). An end with no help point has no output. O(n)
    /// in the d nodes.
    ///
    /// # Panics
    ///
    /// For an end with a help vector (task G.7), and for the stops of [`Self::output_parameter_end`].
    pub(crate) fn output_help_points(&mut self, p: Id<super::Partition>) {
        let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
        for list in lists {
            for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list) {
                for i in 0..2 {
                    let data = &self.d_nodes[d].data;
                    if data.parameters[i].is_some() {
                        self.output_parameter_end(VNode::D(d), i);
                    } else {
                        assert!(
                            !data.help_points[i],
                            "DCM2_dim_end::output (0x389650) of a help point comes with task G.7"
                        );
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
    /// 1. v = |P′(t)| (slot 61 with `true`). If Lg > v, v = (2π − 0) × 0.01.
    /// 2. s = ((factor + 1) × 1.97865342) × (size / v). If s > π/2, s = `map_into_range(s, 0, π/4)`.
    /// 3. s is negated if 0.5 < factor. Then `set_value(map_to_parametric_limits(s + t))`.
    ///
    /// Slot 116 then calls slot 383 on the p node (+80) of each of the two bonds. The port makes no p node (the add of
    /// a p node stops at `DCM2_combination_ok_for_p_node`, 0x856090), thus that step is open (task B.3, the p nodes on
    /// curves). `mapped_parameter` and `unmapped_parameter` are taken as the identity, because the discontinuity map
    /// of an ellipse has no entry (an interpretation from the first lines of 0x3c1xxx and the measured result).
    ///
    /// # Panics
    ///
    /// For an end with a help vector (task G.7), and for a help parameter on a geometry that is not an ellipse (task
    /// B.3).
    pub(crate) fn jiggle_help_points(&mut self, d: Id<DNode>, jiggler: &mut super::jiggle::Jiggler, size: f64) {
        let v = VNode::D(d);
        for i in 0..2 {
            let Some(end) = self.data(v).parameters[i] else {
                assert!(
                    !self.data(v).help_points[i],
                    "the jiggle of a help vector (DCM2_help_vector::jiggle) comes with task G.7"
                );
                continue;
            };
            if end.help.locked() {
                continue;
            }
            let g = self.bond_geometry(self.end_g_node(v, i));
            assert!(
                g.kind == GeometryKind::ELLIPSE,
                "DCM2_help_parameter::jiggle (0x61b850) of the geometry type {} comes with task B.3",
                g.kind.0
            );
            let globals = self.bond_globals();
            let (ctx, state) = (globals.view, globals.view.state);
            let factor = jiggler.factor();
            let limits = ParametricLimits::ELLIPSE;
            let t = end.help.parameter(state, true);
            let mut len = g.ellipse_evaluator(&ctx, t, true).first.length();
            if globals.accuracy > len {
                len = (limits.hi - limits.lo) * f64::from_bits(0x3F84_7AE1_47AE_147B);
            }
            let mut s = ((factor + 1.0) * f64::from_bits(0x3FFF_A890_7D10_4BFE)) * (size / len);
            if s > core::f64::consts::FRAC_PI_2 {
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
    /// # Panics
    ///
    /// For the combination 1 (a line and a circle, task G.7), and for the panics of
    /// [`crate::construct::ellipse::dm_like_minimum_distance`] (0x391440).
    pub(crate) fn classify_help_point_type(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (k1, k2) = (
            self.geometry(self.bonds[h1].g_node).kind.0,
            self.geometry(self.bonds[h2].g_node).kind.0,
        );
        let (t1, t2) = if k1 > k2 { (k2, k1) } else { (k1, k2) };
        let n = self.d_nodes[d].data.help_points.iter().filter(|&&on| on).count();
        let combination = match n {
            1 if t1 == 0 => 2 - i32::from(t2 & !4 == 2),
            1 if t1 == 1 && matches!(t2, 2 | 3) => 1,
            1 => 2,
            2 => 4 - i32::from(t1 == 2 && t2 == 2),
            _ => 0,
        };
        let class = match combination {
            0 => 0,
            1 => panic!("classify_help_point_type (0x40b020) of a line and a circle comes with task G.7"),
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
            let data = self.d_nodes[d].data;
            let globals = self.bond_globals();
            if crate::construct::ellipse::dm_like_minimum_distance(&g1, &g2, &data, &globals) {
                self.d_nodes[d].help_point_class = 0;
            }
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
    #[should_panic(expected = "DCM2_dimension_data::initialise (0x384ae0) of a help parameter in DCM2_v_node")]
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

    #[test]
    fn no_help_point_gives_the_class_0() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(11), p, e, ConstraintKind::DISTANCE);
        s.d_nodes[d].help_point_class = 3;
        s.classify_help_point_type(d);
        assert_eq!(s.d_nodes[d].help_point_class, 0);
    }
}
