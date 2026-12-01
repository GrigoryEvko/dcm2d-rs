//! The data of a parametric curve of the application (`DCM_PARAMETRIC`, the type 4): the evaluation cache
//! `DCM2_parametric_evaluation_cache`, the discontinuity map `DCM2_discontinuity_map`, and the curve extension
//! `DCM2_gm_extension`.
//!
//! The library evaluates a parametric curve only through the callbacks of the application. These types hold the
//! values that the library keeps between the callbacks. They are pure data: the system calls the application, and
//! these types give the decisions of the original (refer to `system::parametric` and `construct::parametric`).

use core::cell::Cell;

use d3u::geom::Vec2;

use super::help_parameter::{ParametricLimits, map_to_period};

/// One entry of the evaluation cache: the parameter, and the point and the two derivatives that the application gave
/// at that parameter (`None` for an output that the library did not ask for).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct CachedEvaluation {
    /// The parameter (+0 of the entry)
    pub t: f64,
    /// P, P′, and P″ (+8, +24, +40), with the three flag bytes +56 thru +58
    pub values: [Option<Vec2>; 3],
}

/// `DCM2_parametric_evaluation_cache` (0x158 bytes, constructor 0x76c880): the last evaluations of the application
/// at the two limits and in a ring of three entries.
///
/// The parametric curve keeps the cache at +488. The caching is off after the constructor (+340 = 0).
#[derive(Clone, PartialEq, Debug)]
pub struct EvaluationCache {
    /// The entry +8 with its flag +328: the evaluation at the second output of the parametric limits
    pub at_second: Option<CachedEvaluation>,
    /// The entry +72 with its flag +329: the evaluation at the first output of the parametric limits
    pub at_first: Option<CachedEvaluation>,
    /// The ring of three entries (+136, 64 bytes each)
    pub ring: [CachedEvaluation; 3],
    /// The number of entries of the ring that hold a value (+332, a maximum of 3)
    pub count: i32,
    /// The index of the last entry that the ring got (+336). The reset writes 2, thus the next entry is 0
    pub last: i32,
    /// The caching flag (+340): `set_cacheing_enabled` (0x76cb60) writes it
    pub enabled: bool,
}

impl Default for EvaluationCache {
    /// The constructor `DCM2_parametric_evaluation_cache(const DCM2_parametric*)` (0x76c880): all entries are empty,
    /// the count is 0, the last index is 2, and the caching is off.
    fn default() -> Self {
        Self {
            at_second: None,
            at_first: None,
            ring: [CachedEvaluation::default(); 3],
            count: 0,
            last: 2,
            enabled: false,
        }
    }
}

impl EvaluationCache {
    /// `reset_cached_values` (0x76cb90): the count becomes 0, the last index 2, and the two flags of the limits
    /// become 0. The ring keeps its old values, but the count hides them. O(1).
    pub fn reset(&mut self) {
        self.count = 0;
        self.last = 2;
        self.at_second = None;
        self.at_first = None;
    }

    /// `set_cacheing_enabled(on)` (0x76cb60): write the flag +340. `false` also resets the cache. O(1).
    pub fn set_enabled(&mut self, on: bool) {
        self.enabled = on;
        if !on {
            self.reset();
        }
    }

    /// `get_cached_values(t, &tc, &P, &P′, &P″, flags)` (0x76cbb0) with the parametric accuracy `accuracy`: the
    /// entry near `t`, or `None`. O(1).
    ///
    /// The entry of the second limit is first, then the entry of the first limit: each one is near if accuracy > |t
    /// − tc| (`comisd` with `ja`, thus a NaN is not near). Then the ring entries 0, 1, and 2 of the count: each one
    /// is near unless |t − tc| ≥ accuracy (`comisd` with `jnb`, thus a NaN is near).
    #[must_use]
    pub fn get(&self, t: f64, accuracy: f64) -> Option<CachedEvaluation> {
        for entry in [self.at_second, self.at_first].into_iter().flatten() {
            if accuracy > (t - entry.t).abs() {
                return Some(entry);
            }
        }
        let count = usize::try_from(self.count.clamp(0, 3)).unwrap_or(0);
        self.ring[..count]
            .iter()
            .find(|entry| crate::branch::jb((t - entry.t).abs(), accuracy))
            .copied()
    }

    /// `set_cached_values(t, P, P′, P″)` (0x76ced0) with the parametric limits `limits` (slot 66) and the parametric
    /// accuracy `accuracy`. O(1).
    ///
    /// A parameter near the second limit (accuracy > |t − lo|) goes into the entry of the second limit, a parameter
    /// near the first limit into the entry of the first limit. Each other parameter goes into the next entry of the
    /// ring: the last index becomes 0 after 2, and the count increases to a maximum of 3.
    pub fn set(&mut self, entry: CachedEvaluation, limits: ParametricLimits, accuracy: f64) {
        if accuracy > (entry.t - limits.lo).abs() {
            self.at_second = Some(entry);
        } else if accuracy > (entry.t - limits.hi).abs() {
            self.at_first = Some(entry);
        } else {
            self.last = if self.last == 2 { 0 } else { self.last + 1 };
            if self.count <= 2 {
                self.count += 1;
            }
            let index = usize::try_from(self.last).expect("the last index of the ring is 0 thru 2");
            self.ring[index] = entry;
        }
    }
}

/// One discontinuity of the application: `DCM2_discon_params` (24 bytes) of `collect_external_discontinuities`
/// (0x3bff10).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DisconParams {
    /// The index of the discontinuity on the lower side (+0)
    pub lower_index: i32,
    /// The index of the discontinuity on the upper side (+4)
    pub upper_index: i32,
    /// The parameter of the lower side (+8)
    pub lower: f64,
    /// The parameter of the upper side (+16)
    pub upper: f64,
}

/// The curve data of the two sides of one internal discontinuity: for the lower side (index 0) and the upper side
/// (index 1), the point, the first derivative, and the second derivative. `None` is a clear bit of the flags +128.
pub type SideCurveData = [[Option<Vec2>; 3]; 2];

/// One internal discontinuity of the map: the first 0x88 bytes of an entry of `DCM2_internal_rep_list`, from
/// `construct_internal_discontinuities` (0x3c05b0).
///
/// The curve data is in a cell, because a solve reads the curve through a shared reference and the original fills
/// the cache in a `const` function (`position_and_derivatives`, 0x3c0930).
#[derive(Clone, PartialEq, Debug)]
pub struct InternalDiscontinuity {
    /// The parameter of the lower side (+0)
    pub lower: f64,
    /// The parameter of the upper side (+8)
    pub upper: f64,
    /// The mapped parameter of the lower side (+16): the lower parameter minus the sum of the gaps before it
    pub mapped: f64,
    /// The index of the lower side (+120)
    pub lower_index: i32,
    /// The index of the upper side (+124)
    pub upper_index: i32,
    /// The curve data that `position_and_derivatives` (0x3c0930) keeps, for the lower side (index 0) and the upper
    /// side (index 1): the point (+24, +40), the first derivative (+56, +72), and the second derivative (+88, +104).
    /// `None` is a clear bit of the flags +128
    pub curve: Cell<SideCurveData>,
}

/// `DCM2_discontinuity_map` (0x38 bytes, constructor 0x3bfb30) of a parametric curve (+448).
#[derive(Clone, PartialEq, Debug, Default)]
pub struct DiscontinuityMap {
    /// The internal discontinuities (the list +8, with its count +12)
    pub internal: Vec<InternalDiscontinuity>,
    /// The byte +48: `true` if a discontinuity has a gap (upper − lower > the accuracy)
    pub has_gaps: bool,
}

impl DiscontinuityMap {
    /// `project_and_sort(list)` (0x3c0010) for a curve with limits (`limited`): no change. For a periodic curve,
    /// each parameter goes into the period, and the lower parameter decreases by the period if it is after the upper
    /// parameter. O(n) in the discontinuities.
    ///
    /// `period_limits` are the parametric limits of slot 66 (the period and 0 for a periodic curve), and `tolerance`
    /// is the manager globals +104.
    ///
    /// # Panics
    ///
    /// If the parameters of a periodic curve are not in an increasing sequence: the heap sort and the rotation of the
    /// list (0x3c0010) come with task CB.P.
    pub fn project_and_sort(list: &mut [DisconParams], period_limits: ParametricLimits, tolerance: f64, accuracy: f64) {
        if list.is_empty() || period_limits.limited {
            return;
        }
        let (hi, lo) = (period_limits.hi, period_limits.lo);
        let span = hi - lo;
        for entry in list.iter_mut() {
            entry.lower = map_to_period(entry.lower, tolerance, hi, lo);
            entry.upper = map_to_period(entry.upper, tolerance, hi, lo);
            if entry.lower > entry.upper + accuracy {
                entry.lower -= span;
            }
        }
        let sorted = list
            .windows(2)
            .all(|pair| crate::branch::jbe(pair[0].lower, pair[1].lower));
        assert!(
            sorted,
            "the sort of the discontinuities of a periodic parametric curve (project_and_sort, 0x3c0010) comes with task \
             CB.P"
        );
    }

    /// `construct_internal_discontinuities(list)` (0x3c05b0) with the parametric accuracy `accuracy` (slot 187): the
    /// discontinuities that are nearer than the accuracy become one. O(n) in the discontinuities.
    pub fn construct(&mut self, list: &[DisconParams], accuracy: f64) {
        self.internal.clear();
        self.has_gaps = false;
        let mut gaps = 0.0;
        let mut i = 0;
        while i < list.len() {
            let first = list[i];
            i += 1;
            let (mut lower, mut upper) = (first.lower, first.upper);
            let (mut lower_index, mut upper_index) = (first.lower_index, first.upper_index);
            while i < list.len() {
                let next = list[i];
                if accuracy + upper < next.lower {
                    break;
                }
                if accuracy > (lower - next.lower).abs() && next.lower_index <= lower_index {
                    lower = next.lower;
                    lower_index = next.lower_index;
                }
                if crate::branch::jbe(accuracy, (upper - next.upper).abs()) {
                    if next.upper > upper {
                        upper_index = next.upper_index;
                        upper = next.upper;
                    }
                } else if next.upper_index >= upper_index {
                    upper = next.upper;
                    upper_index = next.upper_index;
                }
                i += 1;
            }
            self.internal.push(InternalDiscontinuity {
                lower,
                upper,
                mapped: lower - gaps,
                lower_index,
                upper_index,
                curve: Cell::new([[None; 3]; 2]),
            });
            if !crate::branch::jbe(upper - lower, accuracy) {
                self.has_gaps = true;
                gaps += upper - lower;
            }
        }
    }

    /// `n_discons(context 0)` (0x3c0810): the number of internal discontinuities. O(1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.internal.len()
    }

    /// `position_and_derivatives(context 0, index, side, …)` (0x3c0930): the point, the first derivative, and the
    /// second derivative of the side `upper` of the internal discontinuity `index` (from 1) that `wanted` asks for.
    /// O(1).
    ///
    /// The map keeps each value with a bit of the flags +128. The values that are wanted and not kept come from one
    /// call of `fetch(app_index, missing)`: `parametric_discon_data` with the index of the side (+120 or +124) and
    /// only those outputs. Then the map keeps them.
    pub fn position_and_derivatives(
        &self,
        index: usize,
        upper: bool,
        wanted: [bool; 3],
        fetch: impl FnOnce(i32, [bool; 3]) -> [Vec2; 3],
    ) -> [Option<Vec2>; 3] {
        let entry = &self.internal[index - 1];
        let s = usize::from(upper);
        let mut kept = entry.curve.get();
        let missing: [bool; 3] = core::array::from_fn(|i| wanted[i] && kept[s][i].is_none());
        if missing.contains(&true) {
            let app_index = if upper { entry.upper_index } else { entry.lower_index };
            let values = fetch(app_index, missing);
            for i in 0..3 {
                if missing[i] {
                    kept[s][i] = Some(values[i]);
                }
            }
            entry.curve.set(kept);
        }
        core::array::from_fn(|i| if wanted[i] { kept[s][i] } else { None })
    }

    /// The parameter of the side `upper` of the internal discontinuity `index` (from 1): `parameter_value(context 0,
    /// index, side)` (0x3c08b0). O(1).
    #[must_use]
    pub fn parameter(&self, index: usize, upper: bool) -> f64 {
        let entry = &self.internal[index - 1];
        if upper { entry.upper } else { entry.lower }
    }

    /// `snapped_parameter(t)` (0x3c1210) of a map with no gap: `t`. O(1).
    ///
    /// # Panics
    ///
    /// For a map with a gap (task CB.P).
    #[must_use]
    pub fn snapped_parameter(&self, t: f64) -> f64 {
        assert!(
            !self.has_gaps,
            "DCM2_discontinuity_map::snapped_parameter (0x3c1210) of a map with a gap comes with task CB.P"
        );
        t
    }

    /// `mapped_parameter(t)` (0x3c0e10) of a map with no gap: `t`. O(1).
    ///
    /// # Panics
    ///
    /// For a map with a gap (task CB.P).
    #[must_use]
    pub fn mapped_parameter(&self, t: f64) -> f64 {
        assert!(
            !self.has_gaps,
            "DCM2_discontinuity_map::mapped_parameter (0x3c0e10) of a map with a gap comes with task CB.P"
        );
        t
    }

    /// `unmapped_parameter(t)` (0x3c0fb0) of a map with no gap: `t`. O(1).
    ///
    /// # Panics
    ///
    /// For a map with a gap (task CB.P).
    #[must_use]
    pub fn unmapped_parameter(&self, t: f64) -> f64 {
        assert!(
            !self.has_gaps,
            "DCM2_discontinuity_map::unmapped_parameter (0x3c0fb0) of a map with a gap comes with task CB.P"
        );
        t
    }
}

/// The bound handler of a parametric curve (+456 and +464), which `DCM2_parametric::new_bound_handler` (0x772110)
/// makes.
#[derive(Clone, PartialEq, Debug)]
pub enum BoundHandler {
    /// `DCM2_para_limits` (0x2ba4a0) of a curve with limits and no discontinuity. Its limits are the two limits of
    /// slot 66, thus the port keeps no value
    Limits,
    /// `DCM2_period_limits` (0x2ba520) of a curve with no limits and no discontinuity. `BH_update` (0x2b9d00) writes
    /// the two limits of slot 66 into its two `DCM2_periodic_limit` objects, thus the port keeps no value
    Period,
    /// `DCM2_gen_bound_handler` (0x2ba590) of a curve with discontinuities
    General(GenBoundHandler),
}

/// The data of a `DCM2_gen_bound_handler` (0x38 bytes) that the port reads. The bounds (+16, the count +24) are a
/// limit, the `DCM2_discontinuity` objects 1 thru n of the map, and a limit. A discontinuity object reads its curve
/// data through slot 74 of the curve, thus through the cache of the map, and the port keeps no copy.
///
/// A solve changes the bound objects and the current bounds through a shared reference to the curve, thus these
/// fields are cells.
#[derive(Clone, PartialEq, Debug)]
pub struct GenBoundHandler {
    /// The byte +49: the curve has no limits (slot 66 gives `false`), thus the two limits are `DCM2_periodic_limit`
    /// objects. Else they are `DCM2_curve_limit` objects
    pub periodic: bool,
    /// The byte +48: the result of the last `update_limits`, and `BH_same_topology` writes 1 when the topology is
    /// the same
    pub valid: bool,
    /// The count of the bounds (+24): the number of discontinuities plus 2
    pub count: usize,
    /// The value of the lower limit (+32 of the bound 0)
    pub lo: f64,
    /// The value of the upper limit (+32 of the last bound)
    pub hi: f64,
    /// The value +56 of the two `DCM2_periodic_limit` objects of a periodic curve (`next_bound`, 0x2c08f0): the upper
    /// value of the last discontinuity for the lower limit (index 0), and the lower value of the first discontinuity
    /// for the upper limit (index 1)
    pub other: [f64; 2],
    /// The bound objects (the array +16 with the capacity +28): the limit, the discontinuities 1 thru n, and the limit
    pub bounds: Vec<BoundObject>,
    /// The indices of the current lower and upper bounds (the dwords +32 and +36)
    pub current: Cell<[usize; 2]>,
    /// The saved indices of `BH_push_state` (the dwords +40 and +44)
    pub saved: Cell<[usize; 2]>,
}

impl GenBoundHandler {
    /// The constructor `DCM2_gen_bound_handler(G)` (0x2ba590) of a curve with no limits (`periodic`): no bound, the
    /// count 0, and the byte +48 clear. O(1).
    #[must_use]
    pub const fn new(periodic: bool) -> Self {
        Self {
            periodic,
            valid: false,
            count: 0,
            lo: 0.0,
            hi: 0.0,
            other: [0.0; 2],
            bounds: Vec::new(),
            current: Cell::new([0, 0]),
            saved: Cell::new([0, 0]),
        }
    }
}

/// The state of one bound object of a `DCM2_gen_bound_handler`: a `DCM2_curve_limit`, a `DCM2_periodic_limit`, or a
/// `DCM2_discontinuity` (0x460 bytes). The values of a bound are not here: a limit keeps its value in
/// [`GenBoundHandler::lo`] and [`GenBoundHandler::hi`], and a discontinuity reads its two parameters from the map.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct BoundObject {
    /// The state (+8) of the steps of a solve: 0 after `BH_initialise`, 2 at the bound, 3 after a step over a
    /// discontinuity, and 1 after a failed step
    pub state: Cell<i32>,
    /// The type (+28) of a discontinuity: 0 before `determine_type` (0x2c09b0), 1 for a smooth discontinuity, 2 for a
    /// corner, 3 and 4 for a discontinuity at a limit of the curve
    pub dcon_type: Cell<i32>,
    /// The byte +32 of a discontinuity (`tolerant`)
    pub tolerant: Cell<bool>,
    /// The active side (+1096) of a discontinuity: `true` for `DCM_DS_UPPER`
    pub active_upper: Cell<bool>,
    /// The curve data (+40) of a limit: the parameter, the point, and the two derivatives at the limit
    pub limit_data: Cell<Option<LimitCurveData>>,
}

impl BoundObject {
    /// `flush_curve_data(keep_side)` (slot 12) of a limit (`DCM2_curve_limit`, 0x2bf2d0: the curve data) and of a
    /// discontinuity (`DCM2_discontinuity`, 0x2bf300: the type, and the active side unless `keep_side`). O(1).
    pub fn flush(&self, keep_side: bool) {
        self.limit_data.set(None);
        self.dcon_type.set(0);
        if !keep_side {
            self.active_upper.set(false);
        }
    }
}

/// The curve data (0x38 bytes) that a `DCM2_curve_limit` keeps: the parameter and the point and the two derivatives
/// of slot 61 at that parameter.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LimitCurveData {
    /// The parameter (+0)
    pub t: f64,
    /// P (+8), P′ (+24), and P″ (+40)
    pub values: [Vec2; 3],
}

/// `DCM2_gm_extension` (0x30 bytes): the extension of a parametric curve at one end.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct CurveExtension {
    /// The `DCM_para_ext_end` (+8): 0 is the minimum end, 1 the maximum end
    pub end: i32,
    /// The `DCM_para_ext_type` (+12)
    pub ext_type: i32,
    /// The `DCM_para_ext_start_type` (+16)
    pub start_type: i32,
    /// The `DCM_para_ext_end_type` (+20)
    pub end_type: i32,
    /// The two parameters of the extension (+24, +32)
    pub parameters: [f64; 2],
    /// The active flag (+40): `DCM2_disable_parametric_extensions` clears it for a time
    pub active: bool,
    /// The byte +41: the extension comes from the profile frustum (the call origin 1)
    pub profile: bool,
}
