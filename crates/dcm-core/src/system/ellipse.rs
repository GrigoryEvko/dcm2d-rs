//! The ellipse geometry: `DCM2_ellipse` (constructor 0x43e210, vtable 0xDBDB38) and its reads of the application
//! (notes section 123).
//!
//! An ellipse enters through `add_g`: `g_identify` gives 3. The library makes a `DCM2_ellipse` in
//! `DCM2_g_node::make_geometry_data` (0x5e4750) for each value of option 10000. Then the cache refresh of `add_g` and
//! of each `re_evaluate` reads the four values of the application with slot 175 (`update_cached_value`, measured).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use crate::model::geometry::GeometryValue;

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

    #[test]
    fn the_start_value_is_the_value_of_the_constructor() {
        assert_eq!(
            crate::system::nodes::Geometry::new(GeometryKind::ELLIPSE, AppPtr::from_addr(1), false).cached,
            Some(START_VALUE)
        );
    }
}
