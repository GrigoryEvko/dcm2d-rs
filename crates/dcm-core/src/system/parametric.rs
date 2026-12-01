//! The parametric curve of the application (`DCM_PARAMETRIC`, the type 4): the geometry `DCM2_parametric` (0x1F8
//! bytes, constructor 0x7728d0, vtable 0xdfa4e0), its cache refresh, and its extensions.
//!
//! The library evaluates the curve only through the callbacks of the application (`parametric_evaluator` and the
//! others of the group `Parametric`). The geometry keeps the frame direction (+392), the parametric limits (+408,
//! +416, and the byte +424), the period (+432), the parametric accuracy (+440), the discontinuity map (+448), the two
//! bound handlers (+456, +464), the two extensions (+472, +480), the evaluation cache (+488), and the byte +496 of
//! a profile offset curve.
//!
//! The port keeps this data in [`Geometry::parametric`](super::nodes::Geometry::parametric) as a
//! [`ParametricGeometry`]. The value of the geometry is only the mark
//! [`GeometryValue::Parametric`](crate::model::geometry::GeometryValue::Parametric). A bond reads the curve through
//! [`crate::construct::parametric::ParametricRef`], which calls the application for each evaluation that the cache
//! does not give.
//!
//! The bound handlers are not data of the port: a handler `DCM2_para_limits` (0x2ba4a0) gives back the two limits of
//! slot 66, thus the writes of `update_bounds` (0x772670) and `new_bound_handler` (0x772110) do not change the limits
//! of a curve with no discontinuity and no extension. The other handlers (`DCM2_period_limits` and
//! `DCM2_gen_bound_handler`) stop by name where the port reads them.

use core::cell::RefCell;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::ffi;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;
use crate::model::help_parameter::ParametricLimits;
use crate::model::kinds::GeometryKind;
use crate::model::parametric::{CurveExtension, DisconParams, DiscontinuityMap, EvaluationCache};

/// The parametric limits that the constructor writes (+408 and +416 from 0xba2050, and the byte +424): 1 and −1, with
/// limits. Refer to the same constant of a spline (`SPLINE_CONSTRUCTOR_LIMITS`).
const CONSTRUCTOR_LIMITS: ParametricLimits = ParametricLimits {
    limited: true,
    hi: 1.0,
    lo: -1.0,
};

/// The data of a `DCM2_parametric` of the application. Refer to the module documentation.
#[derive(Clone, PartialEq, Debug)]
pub struct ParametricGeometry {
    /// The direction of the frame (+392): the answer of `parametric_direction`, normalised
    pub direction: Vec2,
    /// The stored limits (+408, +416, and the byte +424). [`Self::limits`] gives the limits of slot 66
    pub stored: ParametricLimits,
    /// The period (+432): the answer of `parametric_period` for a curve with no limits
    pub period: f64,
    /// The parametric accuracy (+440): `calc_par_acc` of the limits of slot 66 (slot 188, 0x770480)
    pub accuracy: f64,
    /// The discontinuity map (+448)
    pub discontinuities: DiscontinuityMap,
    /// The extension at the minimum end (+472, slot 108 `parametric_lower_extension`)
    pub lower: Option<CurveExtension>,
    /// The extension at the maximum end (+480, slot 109 `parametric_upper_extension`)
    pub upper: Option<CurveExtension>,
    /// The evaluation cache (+488). The original changes it in the `const` evaluator, thus it is in a cell
    pub cache: RefCell<EvaluationCache>,
    /// The byte +496 (`pgm_offset_parametric`): 0 for a curve of the application
    pub pgm_offset: bool,
}

impl ParametricGeometry {
    /// The constructor `DCM2_parametric(void*, g2, manager, 4)` (0x7728d0) with the tolerance `relative` (manager
    /// globals +104): the direction (1, 0), the limits 1 and −1, the period 0, the accuracy of those limits, an empty
    /// map, no extension, and an empty cache with the caching off. O(1).
    #[must_use]
    pub fn new(relative: f64) -> Self {
        Self {
            direction: Vec2::new(1.0, 0.0),
            stored: CONSTRUCTOR_LIMITS,
            period: 0.0,
            accuracy: CONSTRUCTOR_LIMITS.accuracy(relative),
            discontinuities: DiscontinuityMap::default(),
            lower: None,
            upper: None,
            cache: RefCell::new(EvaluationCache::default()),
            pgm_offset: false,
        }
    }

    /// The extension object of the end `end`: +472 for `MIN`, +480 for `MAX`. O(1).
    pub fn extension_mut(&mut self, end: ffi::DCM_para_ext_end) -> &mut Option<CurveExtension> {
        if end == ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MIN {
            &mut self.lower
        } else {
            &mut self.upper
        }
    }

    /// Slot 70, `has_limits` (0x7704f0): the byte +424, or an extension object at one end. O(1).
    #[must_use]
    pub fn has_limits(&self) -> bool {
        self.stored.limited || self.lower.is_some() || self.upper.is_some()
    }

    /// Slot 66, `DCM2_parametric::parametric_limits` (0x770920) with the manager globals byte +146 off: the stored
    /// limits, with the second parameter of an active extension in place of the limit of its end. The first output
    /// gets the parameter of the extension +480, the second output that of +472. The result is the byte +424, or an
    /// extension object at one end. O(1).
    #[must_use]
    pub fn limits(&self) -> ParametricLimits {
        let mut limits = self.stored;
        if let Some(upper) = self.upper.filter(|e| e.active) {
            limits.hi = upper.parameters[1];
        }
        if let Some(lower) = self.lower.filter(|e| e.active) {
            limits.lo = lower.parameters[1];
        }
        limits.limited = self.has_limits();
        limits
    }

    /// Slot 73, `parametric_n_discons` (0x7703b0): the number of internal discontinuities of the map, with the
    /// extension context 0 when no extension is active. O(1).
    ///
    /// # Panics
    ///
    /// With an active extension (the context 1, `refresh_curve_ext_cache` 0x3c0df0, task CB.P).
    #[must_use]
    pub fn n_discons(&self) -> usize {
        assert!(
            !self.lower.is_some_and(|e| e.active) && !self.upper.is_some_and(|e| e.active),
            "DCM2_discontinuity_map::n_discons (0x3c0810) with an active extension comes with task CB.P"
        );
        self.discontinuities.count()
    }

    /// Slot 188, `update_parametric_accuracy` (0x770480): the accuracy +440 of the limits of slot 66, then slot 196
    /// (`param_cache_reset_cached_values`). O(1).
    pub fn update_accuracy(&mut self, relative: f64) {
        self.accuracy = self.limits().accuracy(relative);
        self.cache.get_mut().reset();
    }

    /// Slot 200, `update_bounds` (0x772670), and slot 201, `new_bound_handler` (0x772110), then slot 196. O(1).
    ///
    /// The handler of a curve with limits is a `DCM2_para_limits` of the two limits of slot 66, and its limits
    /// (`BH_limits`) are the same two values. Thus the stored limits do not change, and only the cache resets. The
    /// update with the extensions off (`DCM2_disable_parametric_extensions`) reads the same limits.
    ///
    /// # Panics
    ///
    /// For a curve with discontinuities (`DCM2_gen_bound_handler`), for a curve with no limits
    /// (`DCM2_period_limits`), and for an active extension (the handler +464): task CB.P.
    pub fn update_bounds(&mut self) {
        assert!(
            self.n_discons() == 0,
            "the bound handler DCM2_gen_bound_handler of a parametric curve with discontinuities (new_bound_handler, \
             0x772110) comes with task CB.P"
        );
        assert!(
            self.limits().limited,
            "the bound handler DCM2_period_limits of a parametric curve with no limits (new_bound_handler, 0x772110) \
             comes with task CB.P"
        );
        self.cache.get_mut().reset();
    }
}

/// The two ends of `DCM2_parametric::update_extensions` (0x76ddb0), in their order.
const ENDS: [ffi::DCM_para_ext_end; 2] = [
    ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MIN,
    ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MAX,
];

impl<F: Application> System<F> {
    /// The parametric data of the geometry of `g`.
    ///
    /// # Panics
    ///
    /// If the geometry is not a parametric curve of the application.
    #[must_use]
    pub fn parametric_curve(&self, g: Id<GNode>) -> &ParametricGeometry {
        self.geometry(g)
            .parametric
            .as_deref()
            .expect("the geometry is a parametric curve (DCM2_parametric)")
    }

    /// The parametric data of the geometry of `g`, to change it.
    ///
    /// # Panics
    ///
    /// If the geometry is not a parametric curve of the application.
    pub fn parametric_curve_mut(&mut self, g: Id<GNode>) -> &mut ParametricGeometry {
        self.geometry_mut(g)
            .parametric
            .as_deref_mut()
            .expect("the geometry is a parametric curve (DCM2_parametric)")
    }

    /// Slot 66 (`parametric_limits`) of the geometry of `g`: the limits of a spline (`DCM2_spline::parametric_limits`,
    /// 0x5dbfe0) or of a parametric curve of the application ([`ParametricGeometry::limits`]). O(1).
    ///
    /// # Panics
    ///
    /// For another geometry type (task B.3).
    #[must_use]
    pub fn curve_limits(&self, g: Id<GNode>) -> ParametricLimits {
        let geometry = self.geometry(g);
        if let Some(curve) = geometry.parametric.as_deref() {
            return curve.limits();
        }
        assert!(
            geometry.kind == GeometryKind::SPLINE,
            "slot 66 (parametric_limits) of the geometry type {} comes with task B.3",
            geometry.kind.0
        );
        self.spline(g).limits
    }

    /// Slot 175, `DCM2_parametric::update_cached_value(all)` (0x771ea0), of an application curve. O(n) in the
    /// discontinuities.
    ///
    /// 1. The direction +392 gets the answer of `parametric_direction`, normalised (`D3U_normalise`, the manager
    ///    globals byte +26 is 0 in the port). The limit +416 becomes 0.
    /// 2. With `all`: `parametric_limits` writes the two limits, and its result is the byte +424. Without `all`: only a
    ///    curve with limits (slot 70) asks `parametric_limits`, and the byte does not change.
    /// 3. With `all` and no limits: the period +432 gets the answer of `parametric_period`, or 1.0 if the tolerance
    ///    (manager globals +104) is more than the answer (`comisd` with `ja`, 0x772105).
    /// 4. With no limits, the limits become the period and 0.
    /// 5. Slot 188 (the accuracy), the refresh of the discontinuity map, slot 112 (the parameters of the extensions,
    ///    then slot 188 again if the curve has an extension), slot 200 (the bounds), and slot 196 (the cache reset).
    ///
    /// The four calls of slot 70 have no effect, and the frustum writes only the outputs that the application writes.
    pub(crate) fn update_parametric_cache(&mut self, g: Id<GNode>, all: bool) {
        let geometry = self.geometry(g);
        if geometry.internal {
            return;
        }
        let ag = geometry.app;
        let relative = self.globals.resolutions.relative;
        let [x, y] = self.app.parametric_direction(ag);
        let direction = Vec2::new(x, y).normalised();
        let curve = self.parametric_curve_mut(g);
        curve.direction = direction;
        curve.stored.lo = 0.0;
        if all {
            let answer = self.app.parametric_limits(ag);
            let curve = self.parametric_curve_mut(g);
            if let Some([first, second]) = answer {
                curve.stored.hi = first;
                curve.stored.lo = second;
            }
            curve.stored.limited = answer.is_some();
            if !curve.has_limits() {
                let period = self.app.parametric_period(ag);
                self.parametric_curve_mut(g).period = if relative > period { 1.0 } else { period };
            }
        } else if self.parametric_curve(g).has_limits()
            && let Some([first, second]) = self.app.parametric_limits(ag)
        {
            let curve = self.parametric_curve_mut(g);
            curve.stored.hi = first;
            curve.stored.lo = second;
        }
        let curve = self.parametric_curve_mut(g);
        if !curve.has_limits() {
            curve.stored.hi = curve.period;
            curve.stored.lo = 0.0;
        }
        curve.update_accuracy(relative);
        self.refresh_discontinuity_map(g);
        self.update_extensions_parameters(g);
        let curve = self.parametric_curve_mut(g);
        curve.update_bounds();
        curve.cache.get_mut().reset();
    }

    /// `DCM2_discontinuity_map::refresh` (0x3c07b0) of the curve of `g`: collect the discontinuities of the
    /// application, project and sort them, and make the internal discontinuities. O(n) in the discontinuities.
    ///
    /// `collect_external_discontinuities` (0x3bff10) asks `parametric_n_discons`, then for each index from 1
    /// `parametric_discon_data` on the lower side and on the upper side, with only the parameter as output.
    fn refresh_discontinuity_map(&mut self, g: Id<GNode>) {
        let ag = self.geometry(g).app;
        let n = self.app.parametric_n_discons(ag);
        let mut list = Vec::with_capacity(usize::try_from(n).unwrap_or(0));
        for index in 1..=n {
            let parameter = |side| {
                self.app
                    .parametric_discon_data(ag, index, side, [true, false, false, false])
                    .0
            };
            let lower = parameter(ffi::DCM_discontinuity_side::DCM_DS_LOWER);
            let upper = parameter(ffi::DCM_discontinuity_side::DCM_DS_UPPER);
            list.push(DisconParams {
                lower_index: index,
                upper_index: index,
                lower,
                upper,
            });
        }
        let relative = self.globals.resolutions.relative;
        let curve = self.parametric_curve_mut(g);
        let accuracy = curve.accuracy;
        DiscontinuityMap::project_and_sort(&mut list, curve.limits(), relative, accuracy);
        curve.discontinuities.construct(&list, accuracy);
    }

    /// Slot 112, `DCM2_parametric::update_extensions_parameters` (0x76dd50): `DCM2_gm_extension::update_parameters`
    /// (0x5d5840) of the extension +472, then of +480, then slot 188 if the curve has an extension. O(1).
    ///
    /// # Panics
    ///
    /// For an extension object (`update_parameters` asks the application for the parameters: task CB.P).
    fn update_extensions_parameters(&mut self, g: Id<GNode>) {
        let curve = self.parametric_curve(g);
        assert!(
            curve.lower.is_none() && curve.upper.is_none(),
            "DCM2_gm_extension::update_parameters (0x5d5840) of an extension of a parametric curve comes with task CB.P"
        );
    }

    /// `DCM2_parametric::update_extensions(origin)` (0x76ddb0) of the curve of `g` with the call origin 0:
    /// `DCM2_gm_extension::update_extension` (0x5d5370) for the end `MIN` (+472) and then `MAX` (+480), slot 188 if the
    /// result is 0, and slot 200. Return the bits of the two ends. O(1).
    pub(crate) fn update_parametric_extensions(&mut self, g: Id<GNode>) -> u32 {
        let mut bits = 0;
        for end in ENDS {
            bits |= self.update_extension(g, end);
        }
        let relative = self.globals.resolutions.relative;
        let curve = self.parametric_curve_mut(g);
        if bits == 0 {
            curve.update_accuracy(relative);
        }
        curve.update_bounds();
        bits
    }

    /// `DCM2_gm_extension::update_extension(&ext, G, end, origin 0, false)` (0x5d5370) for the end `end` of the curve
    /// of `g`. Return the bits of the result. O(1).
    ///
    /// With the call origin 0, the frustum flag is the byte +41 of the extension (0 with no extension), thus
    /// `parametric_extension_data` asks the application. The answer `DCM_PARA_EXT_NONE` (0) deletes the extension and
    /// gives 0. A start type that is not 0, 1, or 2 gives 1. Else the bits start at 0 (the start type 0), at 0 for the
    /// start types 1 and 2 of the type 3 and the types 18 thru 21, or at 8 (`MIN`) or 64 (`MAX`) for them on other
    /// types.
    ///
    /// Then `parametric_extension_parameters` gives (a, b), and the limits of slot 66 and the accuracy come with the
    /// extensions off. The parameters are bad for `MIN` if b > a, if the accuracy is more than |a − b|, or if the
    /// curve has limits and the second limit minus the accuracy is more than a. For `MAX`, if a > b, if the accuracy
    /// is more than |a − b|, or if the curve has limits and a is more than the first limit plus the accuracy. Bad
    /// parameters add the bit 4 (`MIN`) or 32 (`MAX`). With a bit, the extension is deleted and the bits 2 or 16 and
    /// 1 are added. With no bit, the extension gets the new data and is active.
    ///
    /// # Panics
    ///
    /// For the type `DCM_PARA_EXT_TYPE_...` 2 (the type test of a spline), and for a new extension object (its
    /// evaluator and bounds come with task CB.P).
    fn update_extension(&mut self, g: Id<GNode>, end: ffi::DCM_para_ext_end) -> u32 {
        let geometry = self.geometry(g);
        let ag = geometry.app;
        let kind = geometry.kind.0;
        let existing = *self.parametric_curve_mut(g).extension_mut(end);
        assert!(
            !existing.is_some_and(|e| e.profile),
            "the profile frustum of DCM2_frustum_wrapper::parametric_extension_data (0x55f270) comes with task CB.P"
        );
        let (answer, ext_type, start_type, end_type) = self.app.parametric_extension_data(ag, end);
        if answer == ffi::DCM_para_ext::DCM_PARA_EXT_NONE {
            *self.parametric_curve_mut(g).extension_mut(end) = None;
            return 0;
        }
        let is_min = end == ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MIN;
        let (bad_bit, deleted_bit, start_bit) = if is_min { (4, 2, 8) } else { (32, 16, 64) };
        let mut bits = match start_type.0 {
            0 => 0,
            1 | 2 if kind == 3 || (18..=21).contains(&kind) => 0,
            1 | 2 => start_bit,
            _ => return 1,
        };
        assert!(
            ext_type.0 != 2,
            "the extension type 2 in DCM2_gm_extension::update_extension (0x5d5370) comes with task CB.P"
        );
        let [a, b] = self.app.parametric_extension_parameters(ag, end);
        // `DCM2_disable_parametric_extensions` turns the active extensions off around the reads of slots 66 and 187.
        let curve = self.parametric_curve(g);
        let mut quiet = curve.clone();
        for extension in [&mut quiet.lower, &mut quiet.upper].into_iter().flatten() {
            extension.active = false;
        }
        let limits = quiet.limits();
        let accuracy = curve.accuracy;
        let bad = if is_min {
            b > a || accuracy > (a - b).abs() || (limits.limited && limits.lo - accuracy > a)
        } else {
            a > b || accuracy > (a - b).abs() || (limits.limited && a > accuracy + limits.hi)
        };
        if bad {
            bits |= bad_bit;
        }
        if bits != 0 {
            *self.parametric_curve_mut(g).extension_mut(end) = None;
            return bits | deleted_bit | 1;
        }
        panic!(
            "a new extension of a parametric curve (DCM2_gm_extension::update_extension, 0x5d5370, with the type {}, \
             the start type {}, and the end type {}) comes with task CB.P",
            ext_type.0, start_type.0, end_type.0
        );
    }
}
