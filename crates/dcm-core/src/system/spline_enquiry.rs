//! The spline functions of the C interface that read or move the curve of a spline (task C.1ek):
//! `DCM_enquire_spline` (0x39a700), `DCM_transform_spline` (0x39a710), `DCM_spline_discontinuities` (0x39a740), and
//! `DCM_update_extensions` (0x39a8d0).
//!
//! Each C function is a thunk to a method of `dimension_system`. The method writes only the journal lines, and it
//! calls the manager. The manager reads the partition of the g node (slot 224) and calls the partition function.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::enums::BsStatus;
use dcm_types::ffi;

use super::System;
use super::nodes::GNode;
use super::output::convert_not_changed;
use super::spline::bits::*;
use super::spline_interp::{ClassArgs, equivalence_classes, remove_interpolation_conditions};
use super::spline_replace::missing_arrays;
use super::spline_solver::SolverCondition;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::spline::BsCurve;
use crate::model::status::convert_not_consistent;
use crate::model::transform::Transform2d;
use crate::options::keys;

/// The mask bits that `DCM2_idimension_system::enquire_spline` (0x994880) adds to the mask of the node data (+32) of a
/// spline with no interpolation condition: the bits 0x1 thru 0x2000 and `INTERP_CON_BAL` (0x400000).
const ENQUIRE_WITHOUT_CONDITIONS: u32 = 0x40_3fff;
/// The mask bits that `enquire_spline` adds to the mask of the node data of a spline with interpolation conditions:
/// each bit of `DCM_bs_data_mask` up to 0x800000.
const ENQUIRE_WITH_CONDITIONS: u32 = 0xff_ffff;
/// The mask bit `DCM_BS_DATA_MASK_INTERP_CON_BAL`: the balance of the freedoms of the control points and of the
/// conditions (offset 160 of the data).
pub const INTERP_CON_BAL: u32 = 0x40_0000;
/// The `DCM_bs_iduration` 2, whose vector is `DCM2_ic_node::measured_vector` (0x620a70): the evaluation of the spline.
const MEASURED_DURATION: i32 = 2;
/// The `DCM_bs_dependence` of a spline that interpolates its conditions (`DCM_BS_DEPENDENCE_INTERP`).
const DEPENDENCE_INTERP: i32 = 1;
/// The `DCM_bs_cp_freedom` 1 of a control point (`DCM_BS_CP_FREEDOM_FIXED`).
const CP_FIXED: i32 = 1;

/// The fields of a `DCM_bs_data` that `DCM_enquire_spline` writes. A field that is `None`, or a list that is empty,
/// gets no write. The interpolation lists give the index of the condition (+56 of its `DCM2_ic_node`) with each value,
/// in the sequence of the condition list (+344).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SplineFields {
    /// The `DCM_bs_rigidity` (offset 8)
    pub rigidity: Option<i32>,
    /// The `DCM_bs_periodicity` (offset 12)
    pub periodicity: Option<i32>,
    /// The `DCM_bs_rationality` (offset 16)
    pub rationality: Option<i32>,
    /// The `DCM_bs_dependence` (offset 20)
    pub dependence: Option<i32>,
    /// The `DCM_bs_solving_mode` (offset 24)
    pub solving_mode: Option<i32>,
    /// The `DCM_bs_parameterisation` (offset 28)
    pub parameterisation: Option<i32>,
    /// The degree (offset 32)
    pub degree: Option<i32>,
    /// The number of control points (offset 48)
    pub cp_n: Option<i32>,
    /// The number of interpolation conditions (offset 88)
    pub interp_n: Option<i32>,
    /// The g node of each control point (offset 56), `None` for a null pointer
    pub cp_g_nodes: Vec<Option<Id<GNode>>>,
    /// The vector of each control point (offset 64)
    pub cp_vectors: Vec<[f64; 2]>,
    /// The weight of each control point (offset 72)
    pub cp_weights: Vec<f64>,
    /// The `DCM_bs_cp_freedom` of each control point (offset 80)
    pub cp_freedoms: Vec<i32>,
    /// The knots (offset 40)
    pub knots: Vec<f64>,
    /// The g node of each condition (offset 96), `None` for a null pointer
    pub interp_g_nodes: Vec<(usize, Option<Id<GNode>>)>,
    /// The conditions whose two v nodes (offset 104) get null pointers
    pub interp_v_nodes: Vec<usize>,
    /// The vector of each condition (offset 112)
    pub interp_vectors: Vec<(usize, [f64; 2])>,
    /// The parameter of each condition (offset 120)
    pub interp_parameters: Vec<(usize, f64)>,
    /// The `DCM_bs_itype` of each condition (offset 128)
    pub interp_types: Vec<(usize, i32)>,
    /// The weight of each condition (offset 136)
    pub interp_weights: Vec<(usize, f64)>,
    /// The `DCM_bs_iduration` of each condition (offset 144)
    pub interp_durations: Vec<(usize, i32)>,
    /// The `DCM_bs_istatus` of each condition (offset 152)
    pub interp_statuses: Vec<(usize, i32)>,
    /// The `d_node_status` of each condition (offset 168)
    pub interp_d_statuses: Vec<(usize, i32)>,
    /// The balance of the freedoms (offset 160)
    pub con_bal: Option<i32>,
}

/// The result of [`System::enquire_spline`]: the status, the bits for the second mask of the data (offset 4), and the
/// fields.
#[derive(Clone, Debug, PartialEq)]
pub struct SplineEnquiry {
    /// The `DCM_bs_status`
    pub status: BsStatus,
    /// The mask bits of the bad fields, which the C function adds to the second mask
    pub bad: u32,
    /// The fields that the C function writes
    pub fields: SplineFields,
}

/// Return the index of a condition as an index of the arrays of the data.
///
/// # Panics
///
/// For a negative index: the original writes before the array.
fn condition_index(index: i32) -> usize {
    usize::try_from(index).expect("an interpolation condition has an index that is not negative")
}

/// `DCM2_bs2_basis_funcs::knot_multiplicity(threshold, 3, &count, values, null, false)` (0x2c2d30) of a curve that is
/// not periodic: the distinct knot values strictly inside the parameter range whose multiplicity is `threshold` or more,
/// in the sequence of the knots. The knot type 3 selects the knots that are more than the knot p and less than the
/// knot n − p − 1. O(n) in the knots.
///
/// The walk goes through the runs of equal knots. A run ends at a different knot or at the end of the vector. The
/// compares are `comisd`: a NaN knot starts its own run and is not inside the range.
#[must_use]
pub fn interior_discontinuities(curve: &BsCurve, threshold: i32) -> Vec<f64> {
    let knots = &curve.knots;
    let n = knots.len();
    let p = curve.degree;
    let mut out = Vec::new();
    if n == 0 || n < p + 1 {
        return out;
    }
    let (lo, hi) = (knots[p], knots[n - p - 1]);
    let mut start = 0;
    for i in 1..=n {
        let value = knots[start];
        if i != n && value == knots[i] {
            continue;
        }
        let multiplicity = i32::try_from(i - start).unwrap_or(i32::MAX);
        if threshold <= multiplicity && value > lo && hi > value {
            out.push(value);
        }
        start = i;
    }
    out
}

/// The discontinuity at the start of a periodic spline: the test of `DCM2_spline::update_dcm_spline_geometry`
/// (0x5db6f0, decompiled lines 196 thru 278) after `knot_multiplicity(p, 3)`. `true` if the function puts the start
/// knot p at the head of the discontinuities (+1368). O(n) in the knots.
///
/// With s the knot p and the tolerance `fmax(E, |s|·E)` (E is the relative resolution, manager globals +104), the walk
/// counts the knots from the first, in their sequence, that are more than s − tol. It stops with `false` at the first
/// knot that is more than s + tol, and with `true` when the count is p. If the knots end first, the result is `true`
/// if the count is p or more. A degree of 0 gives `true`.
#[must_use]
pub fn periodic_start_discontinuity(curve: &BsCurve, relative: f64) -> bool {
    let p = curve.degree;
    let knots = &curve.knots;
    let Some(&start) = knots.get(p) else {
        return false;
    };
    let tol = relative.max(start.abs() * relative);
    let (hi, lo) = (tol + start, start - tol);
    let mut count = 0;
    if p > 0 {
        for &knot in knots {
            if knot > hi {
                return false;
            }
            count += usize::from(knot > lo);
            if count >= p {
                break;
            }
        }
    }
    p <= count
}

impl<F: Application> System<F> {
    /// `DCM_enquire_spline(ds, g, data)` (0x39a700): the C++ method (0x39db60), the manager (0x68dde0), and the
    /// partition function `DCM2_idimension_system::enquire_spline` (0x994880). `mask` is the mask of the data, and
    /// `given` has the mask bits of the arrays that are not null. O(n + m) in the control points and the conditions,
    /// plus O(n²) for the balance.
    ///
    /// The C function gives `BAD_DATA` for null data or a null g node, and then writes 0 into the second mask. Then:
    ///
    /// 1. A g node that is not a spline gives `NOT_A_SPLINE`.
    /// 2. `check_bs_data_arrays(data, false)` (0x987fc0): a null array of a mask bit gives `BAD_DATA` with its bit.
    /// 3. The mask must be in the mask of the node data (+32) with the bits 0x1 thru 0x2000 and 0x400000 for a spline
    ///    with no condition, or with each bit up to 0x800000 for a spline with conditions (slot 54,
    ///    `n_interp_conditions`). Else the other bits go into the second mask, and the result is `BAD_DATA`.
    /// 4. `DCM2_spline_g_node_data::enquire_spline(data)` (0x9930d0): refer to the private function `spline_fields`.
    /// 5. With `CP_VECTORS` and the dependee solver of the partition (+2864), a substitute of the g node gives its
    ///    control vectors. The port has no dependee solver (only the dependence constraints make it, and they stop
    ///    in `prepare`), thus this step does nothing.
    ///
    /// The C++ method restores the mask of the data after the call, if step 5 changed it.
    ///
    /// # Panics
    ///
    /// For `SCALE_DIRECTION` in the mask of the node data (a scalable spline), for a condition with the duration 2, and
    /// for a negative balance (task B.3).
    pub fn enquire_spline(&mut self, g: Id<GNode>, mask: u32, given: u32) -> SplineEnquiry {
        let refused = |status, bad| SplineEnquiry {
            status,
            bad,
            fields: SplineFields::default(),
        };
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return refused(BsStatus::NotASpline, 0);
        }
        let missing = missing_arrays(mask, given);
        if missing != 0 {
            return refused(BsStatus::BadData, missing);
        }
        let spline = self.spline(g);
        let extra = if spline.conditions.is_empty() {
            ENQUIRE_WITHOUT_CONDITIONS
        } else {
            ENQUIRE_WITH_CONDITIONS
        };
        let allowed = spline.mask | extra;
        if mask & allowed != mask {
            return refused(BsStatus::BadData, mask & !allowed);
        }
        let fields = self.spline_fields(g, mask);
        SplineEnquiry {
            status: BsStatus::Ok,
            bad: 0,
            fields,
        }
    }

    /// `DCM2_spline_g_node_data::enquire_spline(data)` (0x9930d0) of the spline `g`: the fields of the bits of `mask`.
    /// O(n + m), plus O(n²) for the balance.
    ///
    /// - The scalar fields: the rigidity (+36), the periodicity (`has_limits` with the bit inverted), the rationality
    ///   (slot 139, `spline_rational`, +737), the dependence (+40), the solving mode (+44), the parameterisation
    ///   (+48), the degree (`spline_order(false)` − 1), n (`spline_n_points(false)`), and the number of conditions.
    /// - `CP_G_NODES`: for each control point i, `control_point(i)` (slot 33), then its original (slot 62) if the
    ///   original is not a system node (slot 55), else null.
    /// - `CP_VECTORS`: `spline_control_point(i, false, true)` (slot 142, 0x5db040): (w x, w y)/w of the curve "app-spl"
    ///   if w > 0, else (0, 0), then the transform of the spline in the apply state of its g2 globals. The
    ///   `DCM2_temp_view_model_mode(1)` around the loop changes the state only for a geometry with +32 equal to 8,
    ///   and the +32 of an application spline is 1.
    /// - `CP_WEIGHTS`: the weight of each control point. `CP_FREEDOMS`: the freedom of each control point info (+16).
    ///   `KNOT_VECTOR`: n + p + 1 knots of "app-spl".
    /// - The interpolation fields of each condition of the list (+344), at its index (+56): the g node (+104), two null
    ///   v nodes (the port makes no v node of a condition), the type (+64), the parameter (+72), the vector
    ///   (`DCM2_ic_node::vector`, 0x620000, for the durations 0, 1, and 3, else (0, 0)), the duration (+136), the
    ///   weight (+128), the status (+200), and the d status (+212) with the two conversions of option 10060. A
    ///   periodic spline also writes one more parameter: the port makes no periodic spline.
    /// - `INTERP_CON_BAL`: the balance of `DCM2_remove_interpolation_conditions` (0x2cbf00) with the freedom of each
    ///   control point (`control_point_freedom`, 0x990d90), the classes of `assign_equivalence_classes` (0x9883d0),
    ///   and the type and the weight of each condition.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::enquire_spline`].
    fn spline_fields(&mut self, g: Id<GNode>, mask: u32) -> SplineFields {
        let has = |bit: u32| mask & bit != 0;
        self.use_g2(self.partition_of(g));
        let spline = self.spline(g);
        let curve = &spline.curve;
        let n = curve.points.len();
        let order = curve.degree + 1;
        let to_int = |value: usize| i32::try_from(value).unwrap_or(i32::MAX);
        let mut f = SplineFields {
            rigidity: has(RIGIDITY).then_some(spline.rigidity),
            periodicity: has(PERIODICITY).then_some(i32::from(!spline.limits.limited)),
            rationality: has(RATIONALITY).then_some(i32::from(spline.rational)),
            dependence: has(DEPENDENCE).then_some(spline.dependence),
            solving_mode: has(SOLVING_MODE).then_some(spline.solving_mode),
            parameterisation: has(PARAMETERISATION).then_some(spline.parameterisation),
            degree: has(DEGREE).then_some(to_int(curve.degree)),
            cp_n: has(CP_N).then_some(to_int(n)),
            interp_n: has(INTERP_N).then_some(to_int(spline.conditions.len())),
            ..SplineFields::default()
        };
        if has(CP_G_NODES) {
            f.cp_g_nodes = (0..n)
                .map(|i| {
                    self.control_point(g, i)
                        .map(|cp| self.split_original(cp))
                        .filter(|&original| !self.system_node(original))
                })
                .collect();
        }
        if has(CP_VECTORS) {
            f.cp_vectors = curve
                .points
                .iter()
                .map(|&[wx, wy, w]| {
                    let plain = if w > 0.0 { Vec2::new(wx / w, wy / w) } else { Vec2::ZERO };
                    let p = self.transformed_position(g, plain);
                    [p.x, p.y]
                })
                .collect();
        }
        if has(CP_WEIGHTS) {
            f.cp_weights = curve.points.iter().map(|p| p[2]).collect();
        }
        if has(CP_FREEDOMS) {
            // The freedom of each control point info (+16 of the infos +320). The add of the port stops for
            // `CP_FREEDOMS`, thus each info has the freedom of its constructor: 0 (measured in the CAD model of the
            // seed 8 of the profile api).
            f.cp_freedoms = vec![0; n];
        }
        if has(KNOT_VECTOR) {
            f.knots = curve.knots.iter().copied().take(n + order).collect();
        }
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        for c in &spline.conditions {
            let i = condition_index(c.index);
            if has(INTERP_G_NODES) {
                f.interp_g_nodes.push((i, c.g_node));
            }
            if has(INTERP_V_NODES) {
                f.interp_v_nodes.push(i);
            }
            if has(INTERP_TYPES) {
                f.interp_types.push((i, c.kind));
            }
            if has(INTERP_PARAMETERS) {
                f.interp_parameters.push((i, c.parameter));
            }
            if has(INTERP_VECTORS) {
                assert!(
                    c.duration != MEASURED_DURATION,
                    "DCM2_ic_node::measured_vector (0x620a70) of enquire_spline (0x9930d0) comes with task B.3"
                );
                let vector = if matches!(c.duration, 0 | 1 | 3) {
                    self.interp_vector(c, false)
                } else {
                    [0.0, 0.0]
                };
                f.interp_vectors.push((i, vector));
            }
            if has(INTERP_DURATIONS) {
                f.interp_durations.push((i, c.duration));
            }
            if has(INTERP_WEIGHTS) {
                f.interp_weights.push((i, c.weight));
            }
            if has(INTERP_STATUSES) {
                f.interp_statuses.push((i, c.status));
            }
            if has(INTERP_D_STATUSES) {
                let status = convert_not_changed(version, convert_not_consistent(version, c.solve_status));
                f.interp_d_statuses.push((i, status));
            }
        }
        if has(INTERP_CON_BAL) {
            let conditions: Vec<SolverCondition> = spline
                .conditions
                .iter()
                .map(|c| SolverCondition {
                    kind: c.kind,
                    parameter: 0.0,
                    vector: [0.0, 0.0],
                    weight: c.weight,
                    skip: false,
                })
                .collect();
            // The control points of slot 142 (`spline_control_point(i, false, true)`), the classes with the mask (+32),
            // the order of slot 140, slot 70 is not 1 (periodic), and the linear resolution.
            let points: Vec<[f64; 2]> = (0..n).map(|i| self.spline_control_point(g, i)).collect();
            let freedoms: Vec<i32> = (0..n).map(|i| self.control_point_freedom(g, i)).collect();
            let args = ClassArgs {
                mask: spline.mask,
                order: spline.curve.degree + 1,
                periodic: spline.periodic,
                linear_resolution: self.globals.resolutions.linear,
            };
            let classes = equivalence_classes(&args, &spline.control_nodes, &points, |c| self.split_original(c));
            let balance = remove_interpolation_conditions(&freedoms, &classes, &conditions);
            assert!(
                balance >= 0,
                "the removal of the interpolation conditions (0x2cbf00) with the balance {balance} in enquire_spline \
                 (0x9930d0) comes with task B.3"
            );
            f.con_bal = Some(balance);
        }
        assert!(
            !has(SCALE_DIRECTION),
            "the scale direction (slot 178, 0x5db1a0) of enquire_spline (0x9930d0) comes with task B.3"
        );
        f
    }

    /// `DCM2_spline_g_node_data::control_point_freedom(i)` (0x990d90) of the spline `g`. O(1).
    ///
    /// A spline with the dependence `INTERP` (+40 is 1, slot 52 `an_interp_dependent_spline`) gives 0 (`FREE`). Else
    /// the freedom of the control point info (+16 of the info i at +320) is 1 (`FIXED`), or the original (slot 62) of
    /// the control point (slot 33) is fixed or frozen (+140 is 1 or less, an unsigned compare) and not a system node,
    /// and the result is 1. Else the result is the freedom of the info. The add of the port stops for
    /// `CP_FREEDOMS`, thus the info has the freedom of the constructor, 0.
    fn control_point_freedom(&self, g: Id<GNode>, i: usize) -> i32 {
        if self.spline(g).dependence == DEPENDENCE_INTERP {
            return 0;
        }
        let info = 0;
        let fixed = self.control_point(g, i).is_some_and(|cp| {
            let original = self.split_original(cp);
            (self.g_nodes[original].fixed.0 as u32) <= 1 && !self.system_node(original)
        });
        if fixed { CP_FIXED } else { info }
    }

    /// `DCM_transform_spline(ds, g, mat)` (0x39a710): the C++ method (0x39e190), the manager (0x68de40), and the
    /// partition function `DCM2_idimension_system::transform_spline` (0x98b950). O(n) in the control points.
    ///
    /// A null matrix gives `BAD_DATA`, and a g node that is not a spline gives `NOT_A_SPLINE`. Else
    /// `DCM2_spline::transform_curve` (0x5db190) calls `DCM2_spl_2d::transform(mat)` (0x985440) on the curve "app-spl"
    /// (+520):
    ///
    /// 1. The constructor `DCM2_transform_2d(mat, E, null, null, null)` (0xb169f0) with E at +0x68 of the globals
    ///    pointer +0xD0 of the curve (the relative resolution of the manager globals). It reads (c, s) from row 0
    ///    and normalises it with E, and it reads the translation from column 2.
    /// 2. Slot 6 of the curve, `DCM2_spl_2d::apply(T)` (0x984250): each control point (w x, w y, w) becomes
    ///    (w x', w y', w) with (x', y') = `apply(x / w, y / w)` (0xb18e00). The weights do not change.
    ///
    /// The other curves of the spline ("previous", "inter", and the computed copies) do not change, and the partition
    /// gets no reset. The C function gives `BAD_DATA` for a null g node.
    pub fn transform_spline(&mut self, g: Id<GNode>, matrix: Option<&[[f64; 3]; 3]>) -> BsStatus {
        let Some(m) = matrix else {
            return BsStatus::BadData;
        };
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return BsStatus::NotASpline;
        }
        let mut t = Transform2d::IDENTITY;
        t.set_transform(
            Some(m),
            f64::INFINITY,
            self.globals.resolutions.relative,
            None,
            None,
            None,
        );
        for point in &mut self.spline_mut(g).curve.points {
            let w = point[2];
            let moved = t.apply(Vec2::new(point[0] / w, point[1] / w));
            *point = [w * moved.x, w * moved.y, w];
        }
        BsStatus::Ok
    }

    /// `DCM_spline_discontinuities(ds, g, n, &count, values)` (0x39a740): the C++ method (0x39e780), the manager
    /// (0x68df30), and the partition function `DCM2_idimension_system::spline_discontinuities` (0x98bb10). Return the
    /// status and the parameters of the discontinuities of the derivative `n`. O(n) in the knots.
    ///
    /// A g node that is not a spline gives `NOT_A_SPLINE`. An `n` that is not in 1 thru the degree (the order of slot
    /// 1120 minus 1) gives `BAD_DATA`. The C function writes the count and the values only for `OK`.
    ///
    /// - `n` = 1: the count `parametric_n_discons` (+1232) and the values (+1368) that
    ///   `update_dcm_spline_geometry` (0x5db6f0) writes with `knot_multiplicity(p, 3)` of the curve "app-spl". A
    ///   periodic spline can get the start knot at the head ([`periodic_start_discontinuity`]). Only the change of the
    ///   data of the spline changes the knots of "app-spl", thus the port computes the values again from the knots.
    /// - `n` more than 1: `DCM2_spline::spline_discontinuities(n)` (0x5dce80) calls `knot_multiplicity(p + 1 − n, 3)`
    ///   (the branch of the degree 1 has no path, because n is 1 or less there), also for a periodic spline.
    ///
    /// Refer to [`interior_discontinuities`].
    #[must_use]
    pub fn spline_discontinuities(&self, g: Id<GNode>, n: i32) -> (BsStatus, Option<Vec<f64>>) {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return (BsStatus::NotASpline, None);
        }
        let spline = self.spline(g);
        let order = i32::try_from(spline.curve.degree + 1).unwrap_or(i32::MAX);
        if n <= 0 || n >= order {
            return (BsStatus::BadData, None);
        }
        let mut values = interior_discontinuities(&spline.curve, order - n);
        if n == 1 && spline.periodic && periodic_start_discontinuity(&spline.curve, self.globals.resolutions.relative) {
            values.insert(0, spline.curve.knots[spline.curve.degree]);
        }
        (BsStatus::Ok, Some(values))
    }

    /// `DCM_update_extensions(ds, g)` (0x39a8d0): the C++ method (0x3a1790), the manager (0x690480), and the partition
    /// function `DCM2_idimension_system::update_extensions(g, 0)` (0x641240). O(n) in the nodes of the reset.
    ///
    /// 1. The partition: `reset(P, true)` (the clone 0x640e30), then slot 113 of the geometry (+904) with the call
    ///    origin 0. `DCM2_geometry::update_extensions` (0x274330) gives 1. An ellipse, a parametric curve, and a
    ///    spline (the class alias 3) have `DCM2_parametric::update_extensions` (0x76ddb0): refer to the private
    ///    function `parametric_update_extensions`. Its result is 0 with no extension.
    /// 2. The manager deletes the re-evaluate checker and the dynamic checker. The C function gives 1 for a null g
    ///    node, with no other step.
    ///
    /// # Panics
    ///
    /// For a conic, and for an answer of `parametric_extension_data` that is not `DCM_PARA_EXT_NONE` (the extension
    /// objects, task B.3).
    pub fn update_extensions(&mut self, g: Id<GNode>) -> u32 {
        let p = self.partition_of(g);
        self.reset(p, true);
        let kind = self.geometry(g).kind;
        let result = if kind == GeometryKind::PARAMETRIC {
            self.update_parametric_extensions(g)
        } else if kind.class_alias() == GeometryKind::ELLIPSE {
            self.parametric_update_extensions(g)
        } else {
            1
        };
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// `DCM2_parametric::update_extensions(origin 0)` (0x76ddb0) of the geometry of `g`. The result is 0 with no
    /// extension. O(1).
    ///
    /// `DCM2_gm_extension::update_extension(&ext, G, end, 0, false)` (0x5d5370) runs for the end `MIN` (+472), then
    /// for `MAX` (+480). With the call origin 0 and no extension object, the read of the extension byte +41 gives
    /// `false`, thus `DCM2_frustum_wrapper::parametric_extension_data` (0x55f270) asks the callback of the
    /// application, `parametric_extension_data(g, end)`, with the application pointer of the geometry (+40). The
    /// answer `DCM_PARA_EXT_NONE` deletes the extension object (the port has none), and the result of the end is 0.
    ///
    /// With the result 0 of the two ends, slot 188 (`update_parametric_accuracy`, 0x770480) writes the accuracy +440,
    /// and slot 200 (`update_bounds`, 0x772670) writes the bounds and the limits. The port keeps no accuracy and no
    /// bounds: it computes the accuracy from the limits when it reads it, and the limits of an ellipse and of a
    /// spline do not change. Then slot 196 (`param_cache_reset_cached_values` for a spline) clears a cache that the
    /// port does not have.
    ///
    /// # Panics
    ///
    /// For an answer that is not `DCM_PARA_EXT_NONE` (the extension objects, task B.3), and for a conic (the type 6,
    /// which the port does not make).
    fn parametric_update_extensions(&mut self, g: Id<GNode>) -> u32 {
        let geometry = self.geometry(g);
        assert!(
            geometry.kind != GeometryKind::CONIC,
            "DCM2_parametric::update_extensions (0x76ddb0) of a conic comes with the conic task"
        );
        let app = geometry.app;
        for end in [
            ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MIN,
            ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MAX,
        ] {
            let (kind, ..) = self.app.parametric_extension_data(app, end);
            assert!(
                kind == ffi::DCM_para_ext::DCM_PARA_EXT_NONE,
                "the extension objects of DCM2_gm_extension::update_extension (0x5d5370) come with task B.3"
            );
        }
        0
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::spline::SplineInput;
    use crate::system::test_app::{Shape, TestApp};

    /// The cubic knots of four control points.
    const FOUR: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];

    /// A system with four points and a rigid cubic spline (the mask 0xbc7 of COMSOL, the rationality `RAT`, the weights
    /// 1.0) on the points. Return the system, the spline, and the points.
    fn model() -> (System<TestApp>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (id, p) in [(1, [0.0, 0.0]), (2, [1.0, 2.0]), (3, [3.0, 2.0]), (4, [4.0, 0.0])] {
            app.shapes.insert(id, Shape::Point(p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points: Vec<_> = (1..=4)
            .map(|id| s.add_g(AppPtr::from_addr(id)).expect("a point"))
            .collect();
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0xbc7,
            given: KNOT_VECTOR | CP_G_NODES | CP_WEIGHTS,
            rigidity: 3,
            rationality: 1,
            degree: 3,
            cp_n: 4,
            knots: &FOUR,
            cp_g_nodes: &cp,
            cp_weights: &[1.0; 4],
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        s.app.take_log();
        (s, g, points)
    }

    #[test]
    fn the_enquiry_gives_the_fields_of_the_mask() {
        let (mut s, g, points) = model();
        let enquiry = s.enquire_spline(g, 0x2fff, u32::MAX);
        assert_eq!((enquiry.status, enquiry.bad), (BsStatus::Ok, 0));
        let f = enquiry.fields;
        assert_eq!(
            (f.rigidity, f.periodicity, f.rationality, f.degree, f.cp_n, f.interp_n),
            (Some(3), Some(0), Some(1), Some(3), Some(4), Some(0))
        );
        assert_eq!(f.cp_g_nodes, points.iter().copied().map(Some).collect::<Vec<_>>());
        assert_eq!(f.cp_vectors, [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]]);
        assert_eq!(f.cp_weights, [1.0; 4]);
        assert_eq!(f.knots, FOUR);
        assert!(f.interp_g_nodes.is_empty() && f.con_bal.is_none());
        assert!(s.app.take_log().is_empty(), "no callback");
    }

    #[test]
    fn the_balance_counts_two_freedoms_for_each_control_point_that_is_not_fixed() {
        let (mut s, g, points) = model();
        assert_eq!(s.enquire_spline(g, INTERP_CON_BAL, u32::MAX).fields.con_bal, Some(8));
        s.fix(points[0]);
        assert_eq!(s.enquire_spline(g, INTERP_CON_BAL, u32::MAX).fields.con_bal, Some(6));
    }

    #[test]
    fn the_enquiry_refuses_a_point_a_null_array_and_the_fields_of_the_conditions() {
        let (mut s, g, points) = model();
        assert_eq!(s.enquire_spline(points[0], 0x1, u32::MAX).status, BsStatus::NotASpline);
        let missing = s.enquire_spline(g, CP_VECTORS | KNOT_VECTOR, CP_VECTORS);
        assert_eq!((missing.status, missing.bad), (BsStatus::BadData, KNOT_VECTOR));
        // A spline with no condition refuses the interpolation fields, and each spline refuses the scale direction.
        let refused = s.enquire_spline(g, 0x1 | INTERP_G_NODES | SCALE_DIRECTION, u32::MAX);
        assert_eq!(
            (refused.status, refused.bad),
            (BsStatus::BadData, INTERP_G_NODES | SCALE_DIRECTION)
        );
        assert_eq!(refused.fields, SplineFields::default());
    }

    /// A cubic curve with the knots `knots` and the right number of control points.
    fn cubic(knots: &[f64]) -> BsCurve {
        let n = knots.len() - 4;
        BsCurve::new(3, knots.to_vec(), vec![[0.0, 0.0, 1.0]; n])
    }

    #[test]
    fn a_periodic_spline_has_the_start_discontinuity_only_with_a_multiple_start_knot() {
        // Uniform knots: the knot after the start is more than s + tol.
        let uniform = cubic(&[-0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6]);
        assert!(!periodic_start_discontinuity(&uniform, 1.0e-10));
        // The start knot 0 three times: the count gets to the degree 3.
        let multiple = cubic(&[-0.4, -0.2, 0.0, 0.0, 0.0, 0.4, 0.6, 0.8, 1.0, 1.0, 1.0, 1.4]);
        assert!(periodic_start_discontinuity(&multiple, 1.0e-10));
        // Two equal knots, and the walk gets to a knot after s + tol: no discontinuity.
        let double = cubic(&[-0.4, -0.2, 0.0, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.0, 1.2, 1.4]);
        assert!(!periodic_start_discontinuity(&double, 1.0e-10));
    }

    #[test]
    fn the_discontinuities_are_the_interior_knots_with_a_high_multiplicity() {
        let curve = cubic(&[0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.5, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0]);
        // The derivative 1 (the threshold p = 3): only the knot 0.5 has the multiplicity 3.
        assert_eq!(interior_discontinuities(&curve, 3), vec![0.5]);
        // The derivative 3 (the threshold 1): each distinct interior knot.
        assert_eq!(interior_discontinuities(&curve, 1), vec![0.25, 0.5, 0.75]);
        // The ends are not inside the range.
        let bezier = cubic(&[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        assert!(interior_discontinuities(&bezier, 1).is_empty());
    }

    #[test]
    fn a_nan_knot_is_not_a_discontinuity() {
        let curve = cubic(&[0.0, 0.0, 0.0, 0.0, f64::NAN, 1.0, 1.0, 1.0, 1.0]);
        assert!(interior_discontinuities(&curve, 1).is_empty());
    }
}
