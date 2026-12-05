//! The evaluator of a parametric curve of the application (`DCM2_parametric`, the type 4) in a bond: slot 61
//! (`parametric_evaluator`, 0x775e50) and slot 62 (`smooth_evaluator`, 0x77beb0).
//!
//! The original evaluates the curve through the callback `parametric_evaluator` of the application, with a null
//! output for each derivative that it does not want. The evaluation cache of the curve (+488) gives the values of an
//! earlier call near the same parameter, thus the original asks the application only for the values that the cache
//! does not give. A construction of the port is a function of its bonds, thus the bond holds a reference to the
//! application ([`ParametricCallbacks`]) and to the cache of the curve, and the evaluator calls the application in the
//! sequence of the original.

use d3u::geom::Vec2;
use dcm_frustum::app::CurveValues;
use dcm_types::AppPtr;

use super::geometry::{BondGeometry, ViewContext};
use super::spline_root::{CurveDerivatives, PN_DEFAULT};
use crate::model::parametric::CachedEvaluation;
use crate::system::parametric::ParametricGeometry;

/// The outputs of an evaluation that the caller wants: P, P′, and P″. The original gives a null pointer for each
/// output that it does not want, and the application sees the null pointers.
pub type Wanted = [bool; 3];

/// P and P′: the outputs of `DCM2_parametric_derivatives` with no second derivative, and of the point and tangent
/// reads.
pub const POINT_AND_TANGENT: Wanted = [true, true, false];

/// P, P′, and P″.
pub const ALL_THREE: Wanted = [true, true, true];

/// P only.
pub const POINT_ONLY: Wanted = [true, false, false];

/// The callbacks of the application that the evaluator of a bond calls.
pub trait ParametricCallbacks {
    /// `DCM_parametric_evaluator(P, P′, P″, g, t)` through `DCM2_frustum_wrapper::parametric_evaluator` (0x55ebd0):
    /// the values of the curve `g` at `t`, for the outputs of `requested`. The port sends the deferred reads of the
    /// geometries with no cache first, because they come before the callback in the original.
    fn parametric_evaluator(&self, g: AppPtr, t: f64, requested: Wanted) -> CurveValues;

    /// `DCM_parametric_discon_data(&t, P, P′, P″, g, n, side)` with no parameter output: the values of the side
    /// `upper` of the discontinuity `n` of the curve `g`, for the outputs of `requested`.
    fn parametric_discon_data(&self, g: AppPtr, n: i32, upper: bool, requested: Wanted) -> CurveValues;
}

/// The parametric curve that a bond reads: the data of the `DCM2_parametric` of the system, its application pointer,
/// the callbacks of the application, and Lg (g2 globals +88).
///
/// The original reads the curve through the pointer of the geometry. Thus two references are equal if they borrow the
/// same curve data.
#[derive(Clone, Copy)]
pub struct ParametricRef<'a> {
    /// The data of the curve
    pub curve: &'a ParametricGeometry,
    /// The application pointer of the curve (+40)
    pub app: AppPtr,
    /// The application
    pub callbacks: &'a dyn ParametricCallbacks,
    /// Lg, the linear accuracy of the g2 globals (+88)
    pub accuracy: f64,
}

impl PartialEq for ParametricRef<'_> {
    /// Compare the addresses of the two curves, not their contents. O(1).
    fn eq(&self, other: &Self) -> bool {
        core::ptr::eq(self.curve, other.curve)
    }
}

impl core::fmt::Debug for ParametricRef<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("ParametricRef")
            .field("curve", self.curve)
            .field("app", &self.app)
            .field("accuracy", &self.accuracy)
            .finish_non_exhaustive()
    }
}

// A panic of the port stops the process, and a test that catches a panic of a construction does not read the curve
// after it. The borrow of the evaluation cache ends when the panic unwinds. Thus a reference to a curve is unwind safe,
// as the other parts of a bond geometry.
impl core::panic::UnwindSafe for ParametricRef<'_> {}
impl core::panic::RefUnwindSafe for ParametricRef<'_> {}

/// The requests of `smooth_evaluator` (0x77beb0) to the application: which of P, P′, and P″ it asks for, after the
/// values of the cache. `None` is no callback.
///
/// The decision of the disassembly (0x77bfb4 thru 0x77c062 and 0x77c228 thru 0x77c640), with the wanted outputs (P,
/// P′, P″), the flags (hP, hP′, hP″) of the cache entry near t (all clear with no entry), and d = |t − tc|:
///
/// 1. With no P″ wanted or cached: if d ≤ 0 (a NaN counts as ≤ 0), P is necessary unless hP, and P′ if it is wanted
///    and not cached. If d > 0 and P′ is wanted or cached, P is necessary unless hP, the flag hP′ clears, and P′ is
///    necessary if it is wanted. If d > 0 and P′ is not wanted or cached, P is necessary and the two flags clear.
/// 2. With P″ wanted or cached, and P′ wanted or cached: P is necessary unless hP. P′ is necessary if it is wanted and
///    not cached.
/// 3. With P″ wanted or cached, and P′ not wanted or cached: P is necessary if d > 0 (then hP clears), or unless hP.
///    P′ is not asked for.
///
/// P is asked for if it is wanted and necessary, P′ if it is necessary, and P″ if it is wanted and not cached.
fn requests(wanted: Wanted, cached: [bool; 3], d: f64) -> (Wanted, [bool; 2]) {
    let [want_p, want_d1, want_d2] = wanted;
    let [mut h_p, mut h_d1, h_d2] = cached;
    let positive = d > 0.0;
    let (need_p, need_d1) = if !want_d2 && !h_d2 {
        if !positive {
            (!h_p, want_d1 && !h_d1)
        } else if h_d1 || want_d1 {
            h_d1 = false;
            (!h_p, want_d1)
        } else {
            h_p = false;
            h_d1 = false;
            (true, false)
        }
    } else if h_d1 || want_d1 {
        (!h_p, want_d1 && !h_d1)
    } else if positive {
        h_p = false;
        (true, false)
    } else {
        (!h_p, false)
    };
    let ask_d2 = want_d2 && !h_d2;
    ([want_p && need_p, need_d1, ask_d2], [h_p, h_d1])
}

impl BondGeometry<'_> {
    /// The parametric curve of the application that the geometry borrows. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not a parametric curve of the application.
    #[must_use]
    pub fn parametric_curve(&self) -> ParametricRef<'_> {
        self.parametric
            .expect("the geometry of a parametric curve borrows its data (BondGeometry::parametric)")
    }

    /// Slot 61, `DCM2_parametric::parametric_evaluator(t, P, P′, P″, null, transformed, side, false)` (0x775e50) of
    /// a parametric curve of the application, for the outputs `wanted`. The outputs that the caller does not want are
    /// zero. O(1), and one callback at most.
    ///
    /// With no extension and the side `DCM_PN_DEFAULT` (2), slot 62 (`smooth_evaluator`, 0x77beb0) runs:
    ///
    /// 1. t becomes the snapped parameter of the discontinuity map (slot 227).
    /// 2. With the caching on (+340), the cache entry near t gives tc and its values. Else tc is 0 and no value.
    /// 3. The application gives the values that the cache does not give (the private function `requests`), at t. With
    ///    the caching on,
    ///    the cache keeps the new values with t.
    /// 4. If d = |t − tc| > 0: with hP, P += (t − tc)·P′. Then with hP′, P′ += (t − tc)·P″.
    /// 5. With `transformed` in an apply state that is not 0, a transform T that is not the identity to E and Lg moves
    ///    P (`apply` with the tolerance E), and P′ and P″ get only the rotation of T.
    ///
    /// # Panics
    ///
    /// For an extension object (`DCM2_gm_extension::evaluator`, 0x5d4d60), for a side that is not 2
    /// (`discon_evaluator`), and for the panics of the discontinuity map: task CB.P.
    #[must_use]
    pub fn parametric_app_evaluator(
        &self,
        ctx: &ViewContext,
        t: f64,
        transformed: bool,
        side: i32,
        wanted: Wanted,
    ) -> CurveDerivatives {
        if self.copy_parametric.is_some() {
            // Slot 61 of a `DCM2_copy_parametric` is its own function (0x5d2c50).
            return self.copy_evaluator(ctx, t, transformed, side, wanted);
        }
        let r = self.parametric_curve();
        let curve = r.curve;
        assert!(
            curve.lower.is_none() && curve.upper.is_none(),
            "DCM2_gm_extension::evaluator (0x5d4d60) of a parametric curve comes with task CB.P"
        );
        assert!(
            side == PN_DEFAULT,
            "DCM2_parametric::discon_evaluator of a parametric curve with the side {side} comes with task CB.P"
        );
        let t = curve.discontinuities.snapped_parameter(t);
        let mut cache = curve.cache.borrow_mut();
        let entry = if cache.enabled {
            cache.get(t, curve.accuracy)
        } else {
            None
        };
        let (tc, cached) = entry.map_or((0.0, [None; 3]), |e| (e.t, e.values));
        let d = (t - tc).abs();
        let (asked, [h_p, h_d1]) = requests(wanted, cached.map(|v| v.is_some()), d);
        let mut values = cached.map(|v| v.unwrap_or(Vec2::ZERO));
        if asked.contains(&true) {
            let answer = r.callbacks.parametric_evaluator(r.app, t, asked);
            let mut fresh = [None; 3];
            for ((slot, value), (&ask, answer)) in values.iter_mut().zip(&mut fresh).zip(asked.iter().zip(answer)) {
                if ask {
                    *slot = Vec2::new(answer[0], answer[1]);
                    *value = Some(*slot);
                }
            }
            if cache.enabled {
                cache.set(CachedEvaluation { t, values: fresh }, curve.limits(), curve.accuracy);
            }
        }
        drop(cache);
        let [mut point, mut first, mut second] = values;
        if d > 0.0 {
            // `operator*(double, D3U_vec2)` and `D3U_vec2::operator+=`.
            if h_p {
                point = point + first * (t - tc);
            }
            if h_d1 {
                first = first + second * (t - tc);
            }
        }
        let [want_p, want_d1, want_d2] = wanted;
        let keep = |wanted: bool, v: Vec2| if wanted { v } else { Vec2::ZERO };
        (point, first, second) = (keep(want_p, point), keep(want_d1, first), keep(want_d2, second));
        if transformed && ctx.state.0 != 0 {
            let tr = self.transform(ctx);
            if !tr.am_i_identity(ctx.epsilon, r.accuracy) {
                if want_p {
                    point = tr.apply_with_tolerance(point, ctx.epsilon);
                }
                // The rotation alone for the derivatives, with packed instructions (0x77c4f4 thru 0x77c58a): (y·s) +
                // (x·c) and (y·c) + (x·(−s)).
                let rotate = |d: Vec2| Vec2::new((d.y * tr.s) + (d.x * tr.c), (d.y * tr.c) + (d.x * -tr.s));
                first = rotate(first);
                second = rotate(second);
            }
        }
        CurveDerivatives { point, first, second }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn with_no_cache_the_application_gives_each_wanted_output() {
        assert_eq!(requests(POINT_AND_TANGENT, [false; 3], 2.0).0, POINT_AND_TANGENT);
        assert_eq!(requests(POINT_ONLY, [false; 3], 0.0).0, POINT_ONLY);
        assert_eq!(requests(ALL_THREE, [false; 3], 1.0).0, ALL_THREE);
    }

    #[test]
    fn an_exact_cache_entry_gives_its_values_with_no_callback() {
        assert_eq!(
            requests(POINT_AND_TANGENT, [true, true, false], 0.0),
            ([false; 3], [true, true])
        );
        assert_eq!(requests(POINT_ONLY, [true, false, false], 0.0).0, [false; 3]);
    }

    #[test]
    fn a_near_entry_corrects_the_point_with_a_new_tangent() {
        // d > 0 with no second derivative: P comes from the cache, and the new P′ corrects it.
        assert_eq!(
            requests(POINT_AND_TANGENT, [true, true, false], 1e-12),
            ([false, true, false], [true, false])
        );
        // d > 0 with no derivative wanted or cached: P is asked again.
        assert_eq!(
            requests(POINT_ONLY, [true, false, false], 1e-12),
            (POINT_ONLY, [false, false])
        );
        // With P″ cached, P′ of the cache is corrected with P″, and only P is asked again.
        assert_eq!(
            requests(POINT_AND_TANGENT, [true, true, true], 1e-12),
            ([false; 3], [true, true])
        );
    }
}
