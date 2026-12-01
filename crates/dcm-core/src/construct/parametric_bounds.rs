//! The bound handler `DCM2_gen_bound_handler` (vtable 0xd8ca38) of a parametric curve of the application with
//! discontinuities, in a 1-D solve on the curve (task CB.P).
//!
//! The handler +456 of the curve holds its bounds: the lower limit (index 0), the `DCM2_discontinuity` objects of the
//! internal discontinuities 1 thru n, and the upper limit (index n + 1). A periodic curve has two
//! `DCM2_periodic_limit` objects, a curve with limits two `DCM2_parametric_limit` objects. The two classes derive from
//! `DCM2_curve_limit`: slot 2 (`lower_value`) and slot 4 (`upper_value`) give the one value +32 of the limit.
//!
//! The solve reads the bounds through a shared reference to the curve ([`GenBounds`]). The original changes the bound
//! objects in `const` functions (the curve data of `ensure_curve_data`) and in the handler (the current bounds), thus
//! the port keeps that state in cells of [`GenBoundHandler`] and of the discontinuity map.
//!
//! The vtable of a bound (`DCM2_bound`): slot 2 `lower_value` (+16), slot 3 `set_lower_value`, slot 4 `upper_value`
//! (+32), slot 5 `set_upper_value`, slot 6 `is_limit`, slot 7 `within_resolution`, slot 8 `discontinuity` (+64), slot
//! 9 `accept_action` (+72), slot 10 `ensure_curve_data` (+80), slot 11 `set_active_curve_data` (+88), slot 12
//! `flush_curve_data`, and slot 13 `pt_on_curve` (+104). The vtable of the handler: slot 5 `BH_initialise`, slot 6
//! `BH_limits` (+48), slot 7 `BH_bracket_parameter` (+56), slot 8 `BH_current_bounds`, slot 9 `BH_next_higher` (+72),
//! slot 10 `BH_next_lower` (+80), slot 11 `BH_parameter_accuracy` (+88), and slot 14 `BH_step_over_bound` (+112).

use d3u::geom::Vec2;

use super::bond::BondGlobals;
use super::geometry::BondGeometry;
use super::parametric::{ALL_THREE, ParametricRef};
use super::spline_root::PN_DEFAULT;
use crate::measure::parametric::CurveData;
use crate::model::help_parameter::map_to_period;
use crate::model::parametric::{BoundHandler, BoundObject, GenBoundHandler, LimitCurveData};

/// The kind of a bound of the handler.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BoundKind {
    /// The lower limit (index 0): a `DCM2_periodic_limit` with the byte +48 clear, or a `DCM2_parametric_limit`
    LowerLimit,
    /// The upper limit (the last index): a `DCM2_periodic_limit` with the byte +48 set, or a `DCM2_parametric_limit`
    UpperLimit,
    /// The `DCM2_discontinuity` of the internal discontinuity with this index (from 1)
    Discontinuity(usize),
}

/// The bound handler of a parametric curve with discontinuities, as a 1-D solve on the curve reads it: the curve
/// (the handler +456, its discontinuity map, and the callbacks of the application) and the globals of the bond.
#[derive(Clone, Copy)]
pub struct GenBounds<'a> {
    /// The curve
    pub curve: BondGeometry<'a>,
    /// The globals of the bond: the view of the evaluator and E (manager globals +104)
    pub globals: BondGlobals,
}

impl core::fmt::Debug for GenBounds<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("GenBounds")
            .field("handler", self.handler())
            .finish_non_exhaustive()
    }
}

impl<'a> GenBounds<'a> {
    /// The handler of the parametric curve `curve`, if the curve has a `DCM2_gen_bound_handler`. O(1).
    #[must_use]
    pub fn of(curve: &BondGeometry<'a>, globals: &BondGlobals) -> Option<Self> {
        let r = curve.parametric?;
        matches!(r.curve.handler, Some(BoundHandler::General(_))).then_some(Self {
            curve: *curve,
            globals: *globals,
        })
    }

    /// The parametric curve. O(1).
    fn parametric(&self) -> ParametricRef<'a> {
        self.curve
            .parametric
            .expect("a general bound handler belongs to a parametric curve")
    }

    /// The handler +456 of the curve. O(1).
    ///
    /// # Panics
    ///
    /// If the curve has no general handler.
    #[must_use]
    pub fn handler(&self) -> &'a GenBoundHandler {
        match &self.parametric().curve.handler {
            Some(BoundHandler::General(h)) => h,
            _ => panic!("the curve has a DCM2_gen_bound_handler"),
        }
    }

    /// The bound object of the index `i`. O(1).
    fn object(&self, i: usize) -> &'a BoundObject {
        &self.handler().bounds[i]
    }

    /// The count of the bounds (+24). O(1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.handler().count
    }

    /// The byte +49: the curve has no limits. O(1).
    #[must_use]
    pub fn periodic(&self) -> bool {
        self.handler().periodic
    }

    /// The byte +48: the result of the last `update_limits`. O(1).
    #[must_use]
    pub fn valid(&self) -> bool {
        self.handler().valid
    }

    /// `BH_parameter_accuracy` (slot 11, 0x2b9e80): slot 187 of the curve, the parametric accuracy +440. O(1).
    #[must_use]
    pub fn accuracy(&self) -> f64 {
        self.parametric().curve.accuracy
    }

    /// Slot 71 of the curve (`parametric_period`): the period +432. O(1).
    #[must_use]
    pub fn period(&self) -> f64 {
        self.parametric().curve.period
    }

    /// The kind of the bound of the index `i`. O(1).
    #[must_use]
    pub fn kind(&self, i: usize) -> BoundKind {
        if i == 0 {
            BoundKind::LowerLimit
        } else if i + 1 == self.count() {
            BoundKind::UpperLimit
        } else {
            BoundKind::Discontinuity(i)
        }
    }

    /// The state (+8) of the bound `i`. O(1).
    #[must_use]
    pub fn state(&self, i: usize) -> i32 {
        self.object(i).state.get()
    }

    /// Write the state (+8) of the bound `i`. O(1).
    pub fn set_state(&self, i: usize, state: i32) {
        self.object(i).state.set(state);
    }

    /// The value of a limit: +32 of the limit (`DCM2_curve_limit::upper_value`, 0x2bf2a0). O(1).
    fn limit_value(&self, i: usize) -> f64 {
        if i == 0 { self.handler().lo } else { self.handler().hi }
    }

    /// Slot 2 (`lower_value`) of the bound `i`: the value of a limit, or the lower parameter of a discontinuity
    /// (`DCM2_discontinuity::lower_value`, 0x2c0160, which reads the curve data of the lower side first). O(1), and a
    /// callback for curve data that the map does not keep.
    #[must_use]
    pub fn lower_value(&self, i: usize) -> f64 {
        self.side_value(i, false)
    }

    /// Slot 4 (`upper_value`) of the bound `i`: the value of a limit, or the upper parameter of a discontinuity
    /// (`DCM2_discontinuity::upper_value`, 0x2bff40). O(1), and a callback for curve data that the map does not keep.
    #[must_use]
    pub fn upper_value(&self, i: usize) -> f64 {
        self.side_value(i, true)
    }

    /// The value of the side `upper` of the bound `i`. O(1).
    fn side_value(&self, i: usize, upper: bool) -> f64 {
        match self.kind(i) {
            BoundKind::Discontinuity(index) => {
                self.ensure_curve_data(i, upper);
                self.parametric().curve.discontinuities.parameter(index, upper)
            }
            BoundKind::LowerLimit | BoundKind::UpperLimit => self.limit_value(i),
        }
    }

    /// Slot 10, `ensure_curve_data(side)` of the bound `i`. O(1), and a maximum of one callback.
    ///
    /// - A limit (`DCM2_curve_limit::ensure_curve_data`, 0x2bf3d0) with no curve data asks slot 61 for P, P′, and P″
    ///   at its value (with no transform and the side `DCM_PN_DEFAULT`), and keeps them.
    /// - A discontinuity (0x2bf570) reads the curve data of the side through slot 74 of the curve, thus through the
    ///   cache of the map (`DCM2_discontinuity_map::position_and_derivatives`, 0x3c0930).
    pub fn ensure_curve_data(&self, i: usize, upper: bool) {
        match self.kind(i) {
            BoundKind::Discontinuity(index) => {
                let r = self.parametric();
                let _ =
                    r.curve
                        .discontinuities
                        .position_and_derivatives(index, upper, ALL_THREE, |app_index, missing| {
                            r.callbacks
                                .parametric_discon_data(r.app, app_index, upper, missing)
                                .map(|v| Vec2::new(v[0], v[1]))
                        });
            }
            BoundKind::LowerLimit | BoundKind::UpperLimit => {
                let object = self.object(i);
                if object.limit_data.get().is_none() {
                    let t = self.limit_value(i);
                    let e = self
                        .curve
                        .parametric_app_evaluator(&self.globals.view, t, false, PN_DEFAULT, ALL_THREE);
                    object.limit_data.set(Some(LimitCurveData {
                        t,
                        values: [e.point, e.first, e.second],
                    }));
                }
            }
        }
    }

    /// Slot 11, `set_active_curve_data(side)` of the bound `i`: nothing for a limit (0x2bf2c0). A discontinuity
    /// (0x2bfe20) ensures the curve data of the side and makes the side active (+1096). O(1).
    pub fn set_active_curve_data(&self, i: usize, upper: bool) {
        if matches!(self.kind(i), BoundKind::Discontinuity(_)) {
            self.ensure_curve_data(i, upper);
            self.object(i).active_upper.set(upper);
        }
    }

    /// The curve data of the side `upper` of the bound `i`, after [`Self::ensure_curve_data`]. O(1).
    fn curve_data(&self, i: usize, upper: bool) -> CurveData {
        self.ensure_curve_data(i, upper);
        match self.kind(i) {
            BoundKind::Discontinuity(index) => {
                let map = &self.parametric().curve.discontinuities;
                let [p, d1, d2] = map
                    .position_and_derivatives(index, upper, ALL_THREE, |_, _| {
                        unreachable!("ensure_curve_data keeps the curve data")
                    })
                    .map(|v| v.expect("ensure_curve_data keeps the three values"));
                CurveData {
                    t: map.parameter(index, upper),
                    point: p,
                    first: d1,
                    second: d2,
                }
            }
            BoundKind::LowerLimit | BoundKind::UpperLimit => {
                let data = self
                    .object(i)
                    .limit_data
                    .get()
                    .expect("ensure_curve_data keeps the curve data of a limit");
                CurveData {
                    t: data.t,
                    point: data.values[0],
                    first: data.values[1],
                    second: data.values[2],
                }
            }
        }
    }

    /// `DCM2_discontinuity::lower()` (0x2c0f50) and `upper()` (0x2c0e40) of the discontinuity `i`: the curve data of
    /// the side. O(1).
    #[must_use]
    pub fn side_data(&self, i: usize, upper: bool) -> CurveData {
        self.curve_data(i, upper)
    }

    /// Slot 13, `pt_on_curve(G, transformed)` of the bound `i`: the curve data of the active side of a discontinuity
    /// (0x2c0720), or of a limit (0x2c05a0). With `transformed` and an apply state that is not 0,
    /// `DCM2_curve_bound::do_transform` (0x2c0400): a transform of the curve that is not the identity to E and Lg
    /// moves the point (`apply` with the tolerance E), and the two derivatives get only its rotation. O(1).
    #[must_use]
    pub fn pt_on_curve(&self, i: usize, transformed: bool) -> CurveData {
        let upper = match self.kind(i) {
            BoundKind::Discontinuity(_) => self.object(i).active_upper.get(),
            BoundKind::LowerLimit | BoundKind::UpperLimit => false,
        };
        let mut data = self.curve_data(i, upper);
        let view = &self.globals.view;
        if transformed && view.state.0 != 0 {
            let tr = self.curve.transform(view);
            if !tr.am_i_identity(view.epsilon, self.parametric().accuracy) {
                data.point = tr.apply_with_tolerance(data.point, view.epsilon);
                // The packed instructions of 0x2c0400: (y·s) + (x·c) and (y·c) + (x·(−s)).
                let rotate = |d: Vec2| Vec2::new((d.y * tr.s) + (d.x * tr.c), (d.y * tr.c) + (d.x * -tr.s));
                data.first = rotate(data.first);
                data.second = rotate(data.second);
            }
        }
        data
    }

    /// `DCM2_discontinuity::type(angular, relative)` (0x2c0bd0) of the discontinuity `i`: the type +28, after
    /// `determine_type` (0x2c09b0) if it is 0. O(1).
    ///
    /// `determine_type` ensures the curve data of the lower and then of the upper side. For a curve with limits
    /// (slot 66), a lower parameter nearer to the second limit (lo) than the parametric accuracy gives the type 3,
    /// and an upper parameter nearer to the first limit (hi) the type 4. Else, with the normalised first derivatives
    /// u (lower side) and v (upper side): the type is 1 if `angular ≥ |u × v|` and `u·v ≥ 0`, else 2. The byte +32
    /// (`tolerant`) gets `|u × v| > relative` for the type 1, and `false` for the type 2.
    #[must_use]
    pub fn dcon_type(&self, i: usize, angular: f64, relative: f64) -> i32 {
        let object = self.object(i);
        if object.dcon_type.get() == 0 {
            self.ensure_curve_data(i, false);
            self.ensure_curve_data(i, true);
            let lower = self.curve_data(i, false);
            let upper = self.curve_data(i, true);
            let limits = self.curve.spline_limits();
            if limits.limited {
                let accuracy = self.accuracy();
                if accuracy > (lower.t - limits.lo).abs() {
                    object.dcon_type.set(3);
                    return 3;
                }
                if accuracy > (upper.t - limits.hi).abs() {
                    object.dcon_type.set(4);
                    return 4;
                }
            }
            let u = lower.first.normalised();
            let v = upper.first.normalised();
            let dot = u.dot(v);
            let cross = u.cross(v);
            let smooth = angular >= cross.abs() && dot >= 0.0;
            let (kind, tolerant) = if smooth {
                (1, cross.abs() > relative)
            } else {
                (2, false)
            };
            object.dcon_type.set(kind);
            object.tolerant.set(tolerant);
        }
        object.dcon_type.get()
    }

    /// `DCM2_discontinuity::tolerant()` (0x2c0bf0): the byte +32 of the discontinuity `i`. O(1).
    #[must_use]
    pub fn tolerant(&self, i: usize) -> bool {
        self.object(i).tolerant.get()
    }

    /// `BH_initialise` (slot 5, 0x2b9de0): the state of each bound becomes 0. O(n) in the bounds.
    pub fn initialise(&self) {
        for object in &self.handler().bounds[..self.count()] {
            object.state.set(0);
        }
    }

    /// `BH_limits(&hi, &lo)` (slot 6, 0x2b9e30): the lower value of the bound 0 and the upper value of the last
    /// bound, and the byte +49 (`true` for a periodic curve). O(1).
    #[must_use]
    pub fn limits(&self) -> (bool, f64, f64) {
        let lo = self.lower_value(0);
        let hi = self.upper_value(self.count() - 1);
        (self.periodic(), hi, lo)
    }

    /// The parameter `t` in the period of a periodic curve (`DCM2_g_misc::map_to_period` with the tolerance E and
    /// the two limits), else `t`. O(1).
    fn mapped(&self, t: f64) -> f64 {
        if !self.periodic() {
            return t;
        }
        let lo = self.lower_value(0);
        let hi = self.upper_value(self.count() - 1);
        map_to_period(t, self.globals.epsilon, hi, lo)
    }

    /// `BH_bracket_parameter(&upper, &lower, &x, mg, set)` (slot 7, 0x2bb1e0). The result is the indices of the
    /// lower and the upper bound around `x`, or `None` (`x` does not change). O(log n) in the bounds.
    ///
    /// With no byte +48, the result is `None`. The parameter of a periodic curve goes into the period. Then
    /// [`Self::bounds_for_parameter`] gives the index k, and the result is `None` for −1. Else the bound k gets
    /// `ensure_curve_data(upper)` and `set_active_curve_data(upper)`, then the bound k + 1 the same calls of the lower
    /// side. With `set`, the current bounds (+32, +36) become k and k + 1.
    pub fn bracket_parameter(&self, x: &mut f64, set: bool) -> Option<[usize; 2]> {
        if !self.valid() {
            return None;
        }
        let t = self.mapped(*x);
        let k = usize::try_from(self.bounds_for_parameter(t)).ok()?;
        self.ensure_curve_data(k, true);
        self.set_active_curve_data(k, true);
        self.ensure_curve_data(k + 1, false);
        self.set_active_curve_data(k + 1, false);
        if set {
            self.handler().current.set([k, k + 1]);
        }
        *x = t;
        Some([k, k + 1])
    }

    /// `bounds_for_parameter(t, mg)` (0x2baee0): the index of the lower bound of the interval of `t`, or −1. O(log n)
    /// in the bounds.
    ///
    /// The parameter of a periodic curve goes into the period. A bisection of the bounds finds j, the last bound
    /// whose lower value minus the parametric accuracy is not more than `t` (the compare `v > t` with `comisd`).
    /// Then [`Self::check_bounds_for_parameter`] with j − 1, and with j if that gives −1.
    #[must_use]
    pub fn bounds_for_parameter(&self, t: f64) -> i32 {
        let accuracy = self.accuracy();
        let t = self.mapped(t);
        let count = i32::try_from(self.count()).expect("the count of the bounds fits an int");
        let (first, middle) = if count <= 0 {
            (-2, -1)
        } else {
            let mut i: i32 = -1;
            let mut upper = count;
            let found = loop {
                let m = (i + upper) >> 1;
                let value = self.lower_value(Self::index(m)) - accuracy;
                if value > t {
                    if m - i <= 1 {
                        break i;
                    }
                    upper = m;
                } else {
                    if upper - m <= 1 {
                        break m;
                    }
                    i = m;
                }
            };
            (found - 1, found)
        };
        let r = self.check_bounds_for_parameter(t, first);
        if r == -1 {
            return self.check_bounds_for_parameter(t, middle);
        }
        r
    }

    /// The index of a bound from a non-negative int. O(1).
    fn index(i: i32) -> usize {
        usize::try_from(i).expect("the index of a bound is not negative")
    }

    /// `check_bounds_for_parameter(t, k, relative)` (0x2bacf0): the index of the interval of `t` near the bound k,
    /// or −1. O(1). With a the parametric accuracy, and the `comisd` compares of the disassembly (a NaN takes no
    /// branch that returns an index):
    ///
    /// 1. If 0 < k + 1 < count − 1, with L and U the lower and upper values of the bound k + 1 (U first): if
    ///    `t > L − a`, `L ≥ t`, and `a ≥ U − L`, the result is k + 1.
    /// 2. If k < 0 or k + 1 ≥ count, the result is −1. Else, with U the upper value of the bound k and L the lower value
    ///    of the bound k + 1: if `t > U − a` and `L + a > t`, the result is k.
    /// 3. Else if k is 0 or k + 1 ≥ count, the result is −1. Else, with U and L the upper and lower values of the
    ///    bound k (U first): if `t > L + a` and `U − a > t`, the result is k − 1, else −1.
    #[must_use]
    pub fn check_bounds_for_parameter(&self, t: f64, k: i32) -> i32 {
        let accuracy = self.accuracy();
        let count = i32::try_from(self.count()).expect("the count of the bounds fits an int");
        let next = k + 1;
        if next > 0 && count - 1 > next {
            let u = self.upper_value(Self::index(next));
            let l = self.lower_value(Self::index(next));
            if t > l - accuracy && l >= t && accuracy >= u - l {
                return next;
            }
        }
        if k < 0 || count <= next {
            return -1;
        }
        let u = self.upper_value(Self::index(k));
        let l = self.lower_value(Self::index(next));
        if t > u - accuracy && l + accuracy > t {
            return k;
        }
        if k == 0 || count <= next {
            return -1;
        }
        let u = self.upper_value(Self::index(k));
        let l = self.lower_value(Self::index(k));
        if t > l + accuracy && u - accuracy > t {
            return k - 1;
        }
        -1
    }

    /// `BH_next_higher(&upper, &lower, bound, set)` (slot 9, 0x2b9f20): the bounds of the interval after the bound
    /// `b`. The result is `None` for the last bound of a curve with limits. O(1).
    ///
    /// The last bound of a periodic curve gives the bounds 0 and 1. The lower bound gets `ensure_curve_data(upper)`
    /// and `set_active_curve_data(upper)`, then the upper bound the same calls of the lower side. With `set`, the
    /// current bounds become the two.
    pub fn next_higher(&self, b: usize, set: bool) -> Option<[usize; 2]> {
        let last = self.count() - 1;
        let lower = if b == last {
            if !self.periodic() {
                return None;
            }
            0
        } else {
            b
        };
        let pair = [lower, lower + 1];
        self.activate(pair);
        if set {
            self.handler().current.set(pair);
        }
        Some(pair)
    }

    /// `BH_next_lower(&upper, &lower, bound, set)` (slot 10, 0x2ba070): the bounds of the interval before the bound
    /// `b`. The result is `None` for the bound 0 of a curve with limits. O(1).
    ///
    /// The bound 0 of a periodic curve gives the last two bounds. The upper bound gets `ensure_curve_data(lower)` and
    /// `set_active_curve_data(lower)`, then the lower bound the same calls of the upper side. With `set`, the current
    /// bounds become the two.
    pub fn next_lower(&self, b: usize, set: bool) -> Option<[usize; 2]> {
        let upper = if b == 0 {
            if !self.periodic() {
                return None;
            }
            self.count() - 1
        } else {
            b
        };
        let pair = [upper - 1, upper];
        self.ensure_curve_data(upper, false);
        self.set_active_curve_data(upper, false);
        self.ensure_curve_data(upper - 1, true);
        self.set_active_curve_data(upper - 1, true);
        if set {
            self.handler().current.set(pair);
        }
        Some(pair)
    }

    /// The calls of `BH_next_higher` and `BH_current_bounds` (slot 8, 0x2b9e90) on the two bounds `pair`: the
    /// upper side of the lower bound, then the lower side of the upper bound. O(1).
    fn activate(&self, pair: [usize; 2]) {
        self.ensure_curve_data(pair[0], true);
        self.set_active_curve_data(pair[0], true);
        self.ensure_curve_data(pair[1], false);
        self.set_active_curve_data(pair[1], false);
    }

    /// `BH_current_bounds(&upper, &lower)` (slot 8, 0x2b9e90): the current bounds (+32, +36), with the calls of
    /// [`Self::next_higher`] on them. O(1).
    #[must_use]
    pub fn current_bounds(&self) -> [usize; 2] {
        let pair = self.handler().current.get();
        self.activate(pair);
        pair
    }

    /// `BH_step_over_bound(t, h, mg)` (slot 14, 0x2bb070): 2 with no byte +48 or with no interval of `t`. Else, with
    /// the interval [k, k + 1] of `t` (in the period of a periodic curve) and the parametric accuracy a: for h ≤ 0,
    /// 1 if the upper value of the bound k plus a is more than t + h, and for h > 0, 1 if t + h is more than the lower
    /// value of the bound k + 1 minus a. Else 0. O(log n) in the bounds.
    #[must_use]
    pub fn step_over_bound(&self, t: f64, h: f64) -> i32 {
        if !self.valid() {
            return 2;
        }
        let Ok(k) = usize::try_from(self.bounds_for_parameter(t)) else {
            return 2;
        };
        let t = self.mapped(t);
        let accuracy = self.accuracy();
        let to = t + h;
        let over = if h <= 0.0 {
            self.upper_value(k) + accuracy > to
        } else {
            to > self.lower_value(k + 1) - accuracy
        };
        i32::from(over)
    }

    /// `DCM2_periodic_limit::next_bound()` (0x2c08f0) of the limit `i` of a periodic curve: the value +56 plus the
    /// period for the upper limit (the byte +48), else the value +56 minus the period. O(1).
    #[must_use]
    pub fn next_bound(&self, i: usize) -> f64 {
        let h = self.handler();
        if i == 0 {
            h.other[0] - self.period()
        } else {
            self.period() + h.other[1]
        }
    }
}
