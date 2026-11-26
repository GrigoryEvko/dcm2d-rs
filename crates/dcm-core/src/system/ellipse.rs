//! The ellipse geometry: `DCM2_ellipse` (constructor 0x43e210, vtable 0xDBDB38) and its reads of the application
//! (notes section 123).
//!
//! An ellipse enters through `add_g`: `g_identify` gives 3. The library makes a `DCM2_ellipse` in
//! `DCM2_g_node::make_geometry_data` (0x5e4750) for each value of option 10000. Then the cache refresh of `add_g` and
//! of each `re_evaluate` reads the four values of the application with slot 175 (`update_cached_value`, measured).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::Bond;
use super::{Partition, System};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;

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
    fn the_start_value_is_the_value_of_the_constructor() {
        assert_eq!(
            crate::system::nodes::Geometry::new(GeometryKind::ELLIPSE, AppPtr::from_addr(1), false).cached,
            Some(START_VALUE)
        );
    }
}
