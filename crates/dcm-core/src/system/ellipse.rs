//! The ellipse geometry: `DCM2_ellipse` (constructor 0x43e210, vtable 0xDBDB38) and its reads of the application
//! (notes section 123).
//!
//! An ellipse enters through `add_g`: `g_identify` gives 3. The library makes a `DCM2_ellipse` in
//! `DCM2_g_node::make_geometry_data` (0x5e4750) for each value of option 10000. Then the cache refresh of `add_g` and
//! of each `re_evaluate` reads the four values of the application with slot 175 (`update_cached_value`, measured).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, GNode, VNode};
use super::{Partition, System};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::list::nodes_of;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default).
const EQUIVALENCE_PROCESSING: i32 = 10_510;

/// The value that the constructor `DCM2_ellipse` (0x43e210) writes before the first read: the centre (0, 0), the
/// direction (1, 0), and the radii 2.0 and 1.0 (the 16 bytes at 0xB90D10 at +568).
pub const START_VALUE: GeometryValue = GeometryValue::Ellipse {
    centre: Vec2::ZERO,
    direction: Vec2::new(1.0, 0.0),
    major_radius: 2.0,
    minor_radius: 1.0,
};

impl<F: Application> System<F> {
    /// `DCM2_ellipse::update_cached_value(all)` (slot 175, 0x43f120) of an application ellipse `ag`: return the
    /// answers of the application and the cached value.
    ///
    /// The callbacks, in this order: `ellipse_center` (frustum slot +72), `ellipse_direction` (+80),
    /// `ellipse_major_radius` (+88), and `ellipse_minor_radius`. The calls of the base getters have the transform
    /// argument 0, thus no transform applies. The direction argument of `D3U_normalise` is `byte +26 of the manager
    /// globals != 1` (0x43f236): the port has 0 in that byte, thus the direction is normalised, as for a line. The
    /// argument `all` has no effect.
    ///
    /// Then the original calls `bad_radii` (a const function, the result is not used), `flush_discontinuity_map`,
    /// `calc_par_acc` (+440), slot 112, and slot 200 (`update_bounds`). The port keeps no parameter accuracy, no
    /// discontinuity map, and no bounds. They have no callback, and the task that reads them adds them.
    pub(crate) fn read_ellipse(&self, ag: AppPtr) -> (GeometryValue, GeometryValue) {
        let centre = vec(self.app.ellipse_center(ag));
        let direction = vec(self.app.ellipse_direction(ag));
        let major_radius = self.app.ellipse_major_radius(ag);
        let minor_radius = self.app.ellipse_minor_radius(ag);
        let answers = GeometryValue::Ellipse {
            centre,
            direction,
            major_radius,
            minor_radius,
        };
        let value = GeometryValue::Ellipse {
            centre,
            direction: direction.normalised(),
            major_radius,
            minor_radius,
        };
        (answers, value)
    }

    /// Write the help parameters of the copy of the dimension data in a bond back to the d node of the bond `h`, after
    /// a construction. O(1).
    ///
    /// The original keeps a pointer to the dimension data of the d node in the bond (+16), thus
    /// `DCM2_dm_set_help_parameter` (0x38c9b0) of a construction (for example [`crate::construct::ellipse::t_p_pa`])
    /// writes the d node directly. The port keeps a copy, and this function writes only its help parameter ends. A d
    /// node with no help parameter end does not change.
    pub(crate) fn store_bond_help_parameters(&mut self, h: Id<Bond>, b: &BondData) {
        let Some(data) = b.dimension else {
            return;
        };
        let d = self.bonds[h].d_node;
        let node = &mut self.d_nodes[d].data;
        if node.parameters.iter().any(Option::is_some) {
            node.parameters = data.parameters;
        }
    }

    /// The help point part of `DCM2_d_node::reset_for_compute(a1)` (0x3fe9c0) of the d node `d` in the partition `p`.
    /// O(1).
    ///
    /// 1. Slot 17 of the dimension data (+136, `reset_help_points(false, a1)`, 0x37fe20, read from the relocations of
    ///    the vtable 0xDB6468): [`Self::reset_end_help_points`] on end 0, then end 1.
    /// 2. If `a1` is `false` and [`Self::use_t_nodes`] is `false`: slot 20 (+160, `reset_all_locked_help`, 0x37ffc0),
    ///    [`Self::reset_all_locked_help`].
    ///
    /// Then the original calls `re_initialise_value` on the t node (+80) of each of the two bonds. The bonds of the
    /// port have no t node (task B.2). The equal derivative handler (+288) is null for a d node of `dimension_list`
    /// other than EQUAL_DISTANCE, which has its own slot 189 in the port. Measured with `gdb` in
    /// `b3_point_ellipse_distance`: the states 5 and 4 of the two compute passes do not call `update_hp_cache`.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::reset_end_help_points`] and [`Self::reset_all_locked_help`].
    pub(crate) fn reset_dimension_help_points(&mut self, p: Id<Partition>, d: Id<DNode>, a1: bool) {
        let v = VNode::D(d);
        for i in 0..2 {
            self.reset_end_help_points(v, i, false, a1);
        }
        if !a1 && !self.use_t_nodes(p) {
            self.reset_all_locked_help(v);
        }
    }

    /// `DCM2_d_node_list::update_help_points()` (0x72de00) of `tidy_up` (0x6486b0, decompiled lines 119 and 120) on
    /// `dimension_list` (+104), then on `system_dimension_list` (+144) of the partition `p`. O(d).
    ///
    /// Each d node gets slot 194. The base `DCM2_d_node::update_help_points` (0x404b30) does nothing if
    /// `DCM2_dimension_data::n_help_points` is 0, which is the case of each d node with no help object.
    ///
    /// # Panics
    ///
    /// For a d node with a help object: `update_help_data` (0x3fece0) and `DCM2_dm_update_help_points` (0x395280)
    /// write the help points of the data again after the solve (task B.3).
    pub(crate) fn update_help_points(&self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.dimensions, q.system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let data = &self.d_nodes[d].data;
                if data.parameters.iter().any(Option::is_some) || data.help_points.contains(&true) {
                    panic!(
                        "DCM2_d_node::update_help_points (0x404b30) of a d node with help points comes with task B.3"
                    );
                }
            }
        }
    }

    /// `DCM2_idimension_system::use_t_nodes()` (0xaf7ca0) of the partition `p`: the manager globals byte +16, or a
    /// sum of the two t node counts of the global data (+148 and +152) that is more than 0. O(1).
    ///
    /// Only the backdoor `DCM2_set_use_t_nodes` (0x2b2ea0) sets the byte +16. The port has no backdoor, thus the byte
    /// is 0. The counts are [`super::prepare::GlobalData::t_nodes`].
    #[must_use]
    pub(crate) fn use_t_nodes(&self, p: Id<Partition>) -> bool {
        self.partitions[p].global_data.t_nodes > 0
    }

    /// `DCM2_imply_ellipse_cardinal_points(system)` (0x455580) of the partition `p`, at the decompiled line 587 of
    /// `prune_overconstrained` (0x644410). O(1) in the port.
    ///
    /// The original acts only if the manager globals byte +16 is set, if option 1038100 is on, or if option 10510 is
    /// more than 0, and if [`Self::use_t_nodes`] is `true`. Then it walks the type classes, and makes a t node at a
    /// cardinal point (the parameter 0, π/2, π, or 3π/2) for a t node on an ellipse. The result is `true` if it made
    /// one. Else the result is `false`, and the prune continues with `DCM2_prune_reflexive`.
    ///
    /// The four ellipse scenarios (`b3_` and `e2_`) give `false` (measured with `gdb`): option 10510 is 1, but the
    /// byte +16 and the t node counts are 0.
    ///
    /// # Panics
    ///
    /// If the original walks the type classes: the port has no type class and no t node (the t nodes, task B.2).
    pub(crate) fn imply_ellipse_cardinal_points(&self, p: Id<Partition>) {
        let options = &self.globals.options;
        if !(options.flag(X2D_BEHAVIOUR) || options.get(EQUIVALENCE_PROCESSING) > 0) {
            return;
        }
        if self.use_t_nodes(p) {
            panic!(
                "DCM2_imply_ellipse_cardinal_points (0x455580) with t nodes comes with task B.2 (the t nodes on \
                 ellipses)"
            );
        }
    }
}

/// The four reads of an ellipse in the apply-transforms state of the system: slot 55 (`ellipse_centre(true)`), slot
/// 56 (`ellipse_direction(true, true)`), slot 57 (`ellipse_major_radius(true)`), and slot 58
/// (`ellipse_minor_radius(true)`), in this order.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EllipseReads {
    /// The centre (slot 55)
    pub centre: Vec2,
    /// The normalised direction (slot 56)
    pub direction: Vec2,
    /// The major radius (slot 57)
    pub major_radius: f64,
    /// The minor radius (slot 58)
    pub minor_radius: f64,
}

/// The under-defined bits of an ellipse: the case 3 of `DCM2_underdef_g_status_calc::calculate()` (0xb60640) with the
/// byte a5 (+60) clear. `jiggled` holds the reads in the state of the jiggled compute, and `solved` the reads in the
/// state of the solve. O(1).
///
/// The bits: 16 if `|c′ − c| > d`, plus 8 if `|u′ × u| > a`, plus 2 if `|a′ − a| > d` (the major radius), plus 4 if
/// `|b′ − b| > d` (the minor radius). The compares are `comisd` with `setnbe` (the centre), `jbe` over the add (the
/// direction, 0xb61421), and `cmova` (the radii), thus a NaN gives no bit. With a5, the bit 8 also comes from
/// `u′·u < 0`, but a solve gives a5 = `false`.
#[must_use]
pub fn ellipse_underdefined_bits(jiggled: EllipseReads, solved: EllipseReads, d: f64, a: f64) -> i32 {
    let mut bits = if (jiggled.centre - solved.centre).length() > d {
        16
    } else {
        0
    };
    if jiggled.direction.cross(solved.direction).abs() > a {
        bits += 8;
    }
    if (jiggled.major_radius - solved.major_radius).abs() > d {
        bits += 2;
    }
    if (jiggled.minor_radius - solved.minor_radius).abs() > d {
        bits += 4;
    }
    bits
}

impl<F: Application> System<F> {
    /// Read an ellipse g node in the apply-transforms state of the system ([`EllipseReads`]): the reads of
    /// `DCM2_underdef_g_status_calc::calculate` (0xb60640, case 3). An ellipse has a cache, thus no read sends a
    /// callback. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not an ellipse, and for a scale of a kind other than 0 (task B.3).
    #[must_use]
    pub(crate) fn ellipse_reads(&self, g: Id<GNode>) -> EllipseReads {
        let geometry = self.bond_geometry(g);
        let ctx = self.bond_globals().view;
        EllipseReads {
            centre: geometry.ellipse_centre(&ctx, true),
            direction: geometry.ellipse_direction(&ctx, true, true),
            major_radius: geometry.ellipse_major_radius(&ctx, true),
            minor_radius: geometry.ellipse_minor_radius(&ctx, true),
        }
    }
}

/// Make a vector of a callback answer.
const fn vec(v: [f64; 2]) -> Vec2 {
    Vec2::new(v[0], v[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::kinds::GeometryKind;
    use crate::system::test_app::{Shape, TestApp};

    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([1.0, 0.5], [3.0, 4.0], 3.0, 1.5));
        System::new(app, 1.0e-8, 1000.0)
    }

    #[test]
    fn add_g_reads_the_four_values_of_an_ellipse_in_the_order_of_the_original() {
        let mut s = system();
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        assert_eq!(
            s.app.take_log(),
            [
                "g_identify(1)",
                "ellipse_center(1)",
                "ellipse_direction(1)",
                "ellipse_major_radius(1)",
                "ellipse_minor_radius(1)"
            ]
        );
        let g = s.geometry(e);
        assert_eq!(g.kind, GeometryKind::ELLIPSE);
        assert_eq!(
            g.cached,
            Some(GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 0.5),
                direction: Vec2::new(3.0, 4.0).normalised(),
                major_radius: 3.0,
                minor_radius: 1.5,
            })
        );
        assert_eq!(
            g.answers,
            Some(GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 0.5),
                direction: Vec2::new(3.0, 4.0),
                major_radius: 3.0,
                minor_radius: 1.5,
            })
        );
    }

    #[test]
    fn each_cache_refresh_reads_the_ellipse_again() {
        let mut s = system();
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        s.app.take_log();
        s.update_g_cache(e, true, 0);
        assert_eq!(s.app.take_log().len(), 4);
    }

    /// The system with the ellipse 1 in one partition, and the id of that partition.
    fn system_with_partition() -> (System<TestApp>, Id<Partition>) {
        let mut s = system();
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.partition_of(e);
        (s, p)
    }

    #[test]
    fn the_cardinal_points_do_nothing_with_no_t_node() {
        let (s, p) = system_with_partition();
        assert!(!s.use_t_nodes(p));
        s.imply_ellipse_cardinal_points(p);
    }

    #[test]
    fn a_t_node_count_gives_use_t_nodes() {
        let (mut s, p) = system_with_partition();
        s.partitions[p].global_data.t_nodes = 1;
        assert!(s.use_t_nodes(p));
    }

    #[test]
    #[should_panic(expected = "DCM2_imply_ellipse_cardinal_points (0x455580) with t nodes")]
    fn the_cardinal_points_stop_with_a_t_node() {
        let (mut s, p) = system_with_partition();
        s.partitions[p].global_data.t_nodes = 1;
        s.imply_ellipse_cardinal_points(p);
    }

    #[test]
    fn the_cardinal_points_do_nothing_without_the_two_options() {
        let (mut s, p) = system_with_partition();
        s.partitions[p].global_data.t_nodes = 1;
        let _ = s.globals.options.set_key(EQUIVALENCE_PROCESSING, 0, || false);
        s.imply_ellipse_cardinal_points(p);
        let _ = s.globals.options.set_key(X2D_BEHAVIOUR, 1, || false);
        let stopped = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.imply_ellipse_cardinal_points(p)));
        assert!(stopped.is_err(), "option 1038100 alone lets the function act");
    }

    #[test]
    fn the_under_defined_bits_of_an_ellipse_count_each_change() {
        let (s, p) = system_with_partition();
        let e = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)
            .into_iter()
            .next()
            .expect("the ellipse is in the unknown list");
        let x0 = s.ellipse_reads(e);
        assert_eq!(x0.centre, Vec2::new(1.0, 0.5));
        assert_eq!(x0.direction, Vec2::new(3.0, 4.0).normalised());
        assert_eq!((x0.major_radius, x0.minor_radius), (3.0, 1.5));
        assert_eq!(ellipse_underdefined_bits(x0, x0, 1.0e-10, 1.0e-10), 0);
        let moved = EllipseReads {
            centre: x0.centre + Vec2::new(1.0, 0.0),
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(moved, x0, 1.0e-10, 1.0e-10), 16);
        let turned = EllipseReads {
            direction: Vec2::new(0.0, 1.0),
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(turned, x0, 1.0e-10, 1.0e-10), 8);
        let resized = EllipseReads {
            major_radius: 4.0,
            minor_radius: 1.0,
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(resized, x0, 1.0e-10, 1.0e-10), 2 + 4);
        // A NaN gives no bit.
        let nan = EllipseReads {
            major_radius: f64::NAN,
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(nan, x0, 1.0e-10, 1.0e-10), 0);
    }

    /// The ellipse 1, the point 2 at (0, 3), and the DISTANCE 10 between them, with the help parameter 1.2 on the
    /// ellipse.
    fn system_with_distance() -> (System<TestApp>, Id<DNode>) {
        let mut s = system();
        s.app.shapes.insert(2, Shape::Point([0.0, 3.0]));
        s.app.dimensions.insert(10, (dcm_types::enums::DType::Distance, 1.0));
        s.app.help_parameters.borrow_mut().insert((10, 1), 1.2);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), p, e).expect("a distance");
        (s, d)
    }

    #[test]
    fn the_reset_of_the_d_node_resets_a_solved_help_parameter_and_reads_no_callback_in_the_state_4() {
        use crate::model::view::ApplyState;
        let (mut s, d) = system_with_distance();
        let p = s.main;
        s.app.take_log();
        let end = |s: &System<TestApp>| s.d_nodes[d].data.parameters[1].expect("an end");
        // A new help parameter (+72 = 3) does not change. The state 5 is in the mask 8496: no callback.
        s.globals.apply_state = ApplyState(5);
        let before = end(&s);
        s.reset_dimension_help_points(p, d, false);
        assert_eq!(end(&s), before);
        // A solved help parameter in the state 4: slot 1 becomes −slot 0, +72 becomes 0, and bit 0 of +36 clears.
        let e = s.d_nodes[d].data.parameters[1].as_mut().expect("an end");
        e.help.set_value(ApplyState(4), 1.25);
        e.help.undo_for_dynamic = false;
        e.mask |= 1;
        e.help.dword_32 = 1;
        let slot_0 = e.help.slots[0];
        s.globals.apply_state = ApplyState(4);
        s.reset_dimension_help_points(p, d, false);
        let after = end(&s);
        assert_eq!(after.help.slots[1].to_bits(), (-slot_0).to_bits());
        assert_eq!((after.help.reset_state, after.mask & 1, after.help.dword_32), (0, 0, 0));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_reset_in_the_state_2_reads_the_parameter_of_the_application() {
        use crate::model::view::ApplyState;
        let (mut s, d) = system_with_distance();
        let p = s.main;
        s.app.take_log();
        s.globals.apply_state = ApplyState(2);
        s.reset_dimension_help_points(p, d, false);
        assert_eq!(s.app.take_log(), ["ellipse_dimension_parameter(10, 1)"]);
        // update_hp_cache(end, true): set_value of the mapped parameter 1.2 into slot 2.
        let end = s.d_nodes[d].data.parameters[1].expect("an end");
        assert_eq!((end.help.reset_state, end.help.slots[2]), (2, 1.2 - end.help.base));
        // With a1 = true, the update does not run.
        s.reset_dimension_help_points(p, d, true);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    #[should_panic(expected = "DCM2_dim_end::reset_locked_help (0x389b40)")]
    fn the_reset_of_a_locked_help_parameter_stops() {
        let (mut s, d) = system_with_distance();
        let p = s.main;
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").help.dword_28 = 1;
        s.reset_dimension_help_points(p, d, false);
    }

    #[test]
    fn the_store_writes_the_help_parameters_of_the_bond_to_the_d_node() {
        let (mut s, d) = system_with_distance();
        let h = s.d_nodes[d].bonds[0];
        let (mut b, _) = s.load_into_bond(h, false);
        let data = b.dimension.as_mut().expect("dimension data");
        let end = data.parameters[1].as_mut().expect("an end");
        end.help.set_value(crate::model::view::ApplyState(2), 1.5);
        end.mask |= 1;
        let expected = data.parameters;
        let kind = data.kind;
        s.store_bond_help_parameters(h, &b);
        assert_eq!(s.d_nodes[d].data.parameters, expected);
        // Only the help parameters change.
        assert_eq!(s.d_nodes[d].data.kind, kind);
        // A bond with no dimension data changes nothing.
        b.dimension = None;
        s.store_bond_help_parameters(h, &b);
        assert_eq!(s.d_nodes[d].data.parameters, expected);
    }

    #[test]
    #[should_panic(expected = "DCM2_d_node::update_help_points (0x404b30)")]
    fn the_update_of_the_help_points_stops_for_an_ellipse_end() {
        let (s, d) = system_with_distance();
        let p = s.partition_of(s.bonds[s.d_nodes[d].bonds[0]].g_node);
        s.update_help_points(p);
    }

    #[test]
    fn the_start_value_is_the_value_of_the_constructor() {
        assert_eq!(
            crate::system::nodes::Geometry::new(GeometryKind::ELLIPSE, AppPtr::from_addr(1), false).cached,
            Some(START_VALUE)
        );
    }
}
