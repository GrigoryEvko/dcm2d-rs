//! The help parameters of the dimension ends on an ellipse: their make in `add_d`, their refresh from
//! `ellipse_dimension_parameter`, and the help point class of a d node (notes sections 57 and 123.4).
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
            let Some(mut end) = self.data(v).parameters[i] else {
                assert!(
                    !self.data(v).help_points[i],
                    "reset_help_points (0x3899b0) of a help vector comes with task G.7"
                );
                continue;
            };
            end.help.dword_32 = 0;
            if end.help.dword_28 == 1 {
                self.data_mut(v).parameters[i] = Some(end);
                continue;
            }
            end.help.reset_for_compute();
            end.mask &= !1;
            self.data_mut(v).parameters[i] = Some(end);
            if !end.help.locked() && !a2 && end.mask & 8 == 0 {
                self.update_hp_cache(v, i, false);
            }
        }
        for end in self.data_mut(v).parameters.iter_mut().flatten() {
            end.initialise();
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
    /// For the combination 1 (a line and a circle, task G.7), and for each class that needs
    /// `DCM2_dm_like_minimum_distance` (0x391440), which comes with task B.3.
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
            panic!(
                "DCM2_dm_like_minimum_distance (0x391440) of the types {k1} and {k2} in classify_help_point_type \
                 comes with task B.3"
            );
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
    #[should_panic(expected = "DCM2_dm_like_minimum_distance (0x391440) of the types 0 and 3")]
    fn a_point_and_an_ellipse_with_a_help_parameter_need_the_minimum_distance_test() {
        let (mut s, p, e) = system();
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, e, ConstraintKind::COINCIDENT);
        s.classify_help_point_type(d);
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
