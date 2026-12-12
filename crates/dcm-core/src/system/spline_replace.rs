//! The change of the data of a spline: `DCM_replace_spline` (0x39a6f0) and `DCM_update_spline` (0x39a6e0) (notes
//! section 123.1), and the copy of the data into the node data that the add of a spline also uses.
//!
//! The C++ methods (0x39d950 and 0x39d3b0) write only the journal and call the manager. `gdb` measured the path of
//! `b3_comsol_replace_spline` (the COMSOL form 0x3c7 with no solve):
//!
//! 1. The manager: `merge_spline_idimension_systems` (0x68d350) and the delete of the two checkers.
//! 2. The partition: `check_bs_data_arrays` (0x987fc0), `check_spline_update_data` (0x996600), and `reset(0, 0, 1,
//!    0)`.
//! 3. The node data: the links of the old control points go (`remove_application_g_node`, two for each point), then
//!    each new control point gets slot 45 (`point_point`) and its two links. `get_control_point_vectors` (0x98b260)
//!    reads the old control points of the curve if their number does not change. Then `update_spline_geometry` with
//!    no reload of the other curves of the `DCM2_spline` ("previous", "inter", and four more).
//! 4. `DCM_update_spline` then calls `DCM2_spline::initialise_caches` (0x5dbf80) if the number of the points of
//!    "previous" (+3208) is not the number of the control points.
//!
//! The record of `b3_comsol_replace_spline` shows the effect of step 3: `DCM_update_spline` with the five control
//! points in a different sequence does not change the curve, because their number does not change.

use dcm_frustum::app::Application;
use dcm_types::enums::BsStatus;

use super::nodes::GNode;
use super::spline::bits::*;
use super::spline::{SplineChange, SplineInput};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;

/// The `DCM2_spline_info` (16 bytes) that `dimension_system::update_spline` (0x39d3b0) gives to the journal writer
/// `DCM2_journal_bs_data` (0x669930) for each of its two lines. `replace_spline` (0x39d950) gives none.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SplineInfo {
    /// The order of the spline (slot 140 with `false`, +0)
    pub order: i32,
    /// The spline is periodic (slot 70 is false, the byte +4)
    pub periodic: bool,
    /// `new_n_control_points(data)` (0x9960f0) of the node data (+8)
    pub control_points: i32,
    /// The number of the conditions (+12): the conditions of the list with the byte +218 at 0, or else
    /// `n_interp_conditions` (slot 54). The port makes no condition with the byte +218, thus the two numbers are the
    /// length of the list
    pub conditions: i32,
}

/// The three callers of the copy of the data into the node data.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum DataChange {
    /// The constructor of the node data (0x99f730) with `update_spline(data, true)` (0x99c9f0): the add
    Add,
    /// `update_spline(data, false)` (0x99c9f0) of `DCM_update_spline`
    Update,
    /// `replace_spline(data, false)` (0x991be0) of `DCM_replace_spline`
    Replace,
}

/// The mask bits of the pointers that `check_bs_data_arrays` (0x987fc0) tests with its second argument false, in its
/// sequence.
const ARRAY_BITS: [u32; 15] = [
    CP_VECTORS,
    CP_G_NODES,
    CP_WEIGHTS,
    KNOT_VECTOR,
    INTERP_VECTORS,
    INTERP_PARAMETERS,
    INTERP_TYPES,
    INTERP_WEIGHTS,
    INTERP_DURATIONS,
    CP_FREEDOMS,
    INTERP_G_NODES,
    INTERP_V_NODES,
    INTERP_STATUSES,
    INTERP_D_STATUSES,
    SCALE_DIRECTION,
];

/// The mask bits of `check_bs_data_arrays(data, false)` (0x987fc0) whose pointer is null: each bit of `ARRAY_BITS` that
/// is in `mask` and not in `given` (the bits of the pointers that are not null). O(1).
#[must_use]
pub(crate) fn missing_arrays(mask: u32, given: u32) -> u32 {
    ARRAY_BITS
        .iter()
        .filter(|&&bit| mask & bit != 0 && given & bit == 0)
        .fold(0, |m, &bit| m | bit)
}

/// `check_knot_vector(order, count, knots, globals)` (0x989200): `true` if the `count` knots do not decrease, no more
/// than `order` neighbours are equal, and the knots `order − 1` and `count − order` are different. Two knots are equal
/// if their difference is less than h = tol max(tol, |k|), with the largest |k| of the knots (`fmax`). O(n) in the
/// knots.
///
/// The compares are the compares of the original: a NaN knot does not stop the tests.
///
/// # Panics
///
/// For fewer knots than `count`, or an index `order − 1` or `count − order` out of the knots: the original reads out
/// of its array.
#[must_use]
pub fn check_knot_vector(order: i32, count: i32, knots: &[f64], tol: f64) -> bool {
    let n = usize::try_from(count).unwrap_or(0);
    let knots = &knots[..n];
    let h = tol * knots.iter().fold(tol, |m, &k| k.abs().max(m));
    if n > 1 {
        if knots.windows(2).any(|w| w[0] > w[1]) {
            return false;
        }
        let mut equal = 1;
        for w in knots.windows(2) {
            if h > (w[0] - w[1]).abs() {
                equal += 1;
                if equal > order {
                    return false;
                }
            } else {
                equal = 1;
            }
        }
    }
    let at = |i: i32| knots[usize::try_from(i).expect("check_knot_vector (0x989200) reads a knot in its array")];
    h <= (at(order - 1) - at(count - order)).abs()
}

impl<F: Application> System<F> {
    /// `DCM_replace_spline(ds, g, data)` (0x39a6f0): the C++ method (0x39d950) and
    /// `DCM2_idim_sys_manager::replace_spline(g, data)` (0x68dbe0). The steps are in the module documentation. `None`
    /// is a null data pointer. O(n m) for n new and m old control points.
    ///
    /// A g node that is not a spline gives `NOT_A_SPLINE` with no second mask. Data with a null array of a mask bit
    /// gives `BAD_DATA` with the bits of the null arrays. Else the result is `OK` with the second mask 0.
    ///
    /// # Panics
    ///
    /// For no data, for a part of the fields, for data that `is_spline` rejects, for `CP_FREEDOMS` and the
    /// interpolation conditions, and for a null control g node (task B.3). Also for a knot array with less than
    /// cp_n + degree + 1 values.
    pub fn replace_spline(&mut self, g: Id<GNode>, data: Option<&SplineInput<'_>>) -> SplineChange {
        self.change_spline(g, data, DataChange::Replace)
    }

    /// `DCM_update_spline(ds, g, data)` (0x39a6e0): the C++ method (0x39d3b0) and
    /// `DCM2_idim_sys_manager::update_spline(g, data)` (0x68d9f0). The steps and the results are the steps and the
    /// results of [`Self::replace_spline`], with the differences of the module documentation. `None` is a null data
    /// pointer. O(n m) for n new and m old control points.
    ///
    /// # Panics
    ///
    /// As [`Self::replace_spline`].
    pub fn update_spline(&mut self, g: Id<GNode>, data: Option<&SplineInput<'_>>) -> SplineChange {
        self.change_spline(g, data, DataChange::Update)
    }

    /// The common steps of the manager functions `replace_spline` (0x68dbe0) and `update_spline` (0x68d9f0). O(n m)
    /// for n new and m old control points.
    ///
    /// 1. A g node that is not a spline gives `NOT_A_SPLINE`, and the second mask stays. A null g node gives
    ///    `BAD_DATA`: the C function tests it.
    /// 2. The second mask of the data becomes 0.
    /// 3. The spline callout of the partition (+2728, slot 3) is not active: the port calls no application spline
    ///    update.
    /// 4. `merge_spline_idimension_systems` (0x68d350): refer to [`Self::merge_spline_partitions`].
    /// 5. The delete of the two checkers (manager +2184 and +2192).
    /// 6. The partition: refer to [`Self::change_spline_in`].
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::merge_spline_partitions`] and [`Self::change_spline_in`] (task B.3).
    fn change_spline(&mut self, g: Id<GNode>, data: Option<&SplineInput<'_>>, kind: DataChange) -> SplineChange {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return SplineChange {
                status: BsStatus::NotASpline,
                bad_mask: None,
            };
        }
        let mut p = self.partition_of(g);
        if let Some(data) = data {
            p = self.merge_spline_partitions(g, data, p);
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let (status, bad) = self.change_spline_in(p, g, data, kind);
        SplineChange {
            status,
            bad_mask: data.map(|_| bad),
        }
    }

    /// `DCM2_idim_sys_manager::merge_spline_idimension_systems(g, data, p, status)` (0x68d350) of the spline `g` in
    /// the partition `p`. Return the merged partition. O(n) in the control points and the conditions.
    ///
    /// 1. With `CP_G_NODES` and its array: the partition of each control g node that is not null merges into `p`,
    ///    for the new number of control points ([`Self::new_n_control_points`]).
    /// 2. With `INTERP_G_NODES` and its array: the partition of each condition g node that is not null merges into
    ///    `p`, for `interp_n` of the data with `INTERP_N`, else the number of the conditions of the node data. With
    ///    `INTERP_TYPES` in the mask, only the `G_COI` conditions merge.
    /// 3. With `INTERP_V_NODES` and its array: the flag walk of the v nodes. Null v nodes change nothing, and the
    ///    result is `true`.
    ///
    /// The original also gives the merged partition a copy of the spline callout of the first partition (+2728, slot
    /// 8). The port has no spline callout.
    ///
    /// # Panics
    ///
    /// For a v node that is not null: the port has only the null state of each v node (task B.3).
    fn merge_spline_partitions(&mut self, g: Id<GNode>, data: &SplineInput<'_>, p: Id<Partition>) -> Id<Partition> {
        let m = data.mask;
        let mut p = p;
        if m & data.given & CP_G_NODES != 0 {
            let n = usize::try_from(self.new_n_control_points(g, data)).unwrap_or(0);
            for &cp in data.cp_g_nodes.iter().take(n).flatten() {
                let q = self.partition_of(cp);
                p = self.merge(p, q);
            }
        }
        if m & data.given & INTERP_G_NODES != 0 {
            let n = if m & INTERP_N != 0 {
                data.interp_n
            } else {
                let owner = self.split_original(g);
                i32::try_from(self.spline(owner).conditions.len()).expect("the conditions of a spline fit an int")
            };
            for i in 0..usize::try_from(n).unwrap_or(0) {
                // The original reads the mask bit, not the pointer of the types.
                if m & INTERP_TYPES != 0 && data.interp.types[i] != super::spline_interp::G_COI {
                    continue;
                }
                if let Some(ic) = data.interp.g_nodes[i] {
                    let q = self.partition_of(ic);
                    p = self.merge(p, q);
                }
            }
        }
        assert!(
            m & data.given & INTERP_V_NODES == 0 || !data.interp.v_nodes.contains(&true),
            "the flag walk of the interpolation v nodes of merge_spline_idimension_systems (0x68d350) comes with task \
             B.3"
        );
        p
    }

    /// `DCM2_spline_g_node_data::new_n_control_points(data)` (0x9960f0) of the spline `g`. O(m) in the m conditions.
    ///
    /// 1. If the node data has `CP_N`, or the data has `CP_N`: `cp_n` of the data with `CP_N`, else the number of the
    ///    control points.
    /// 2. With no `INTERP_TYPES` in the data: the number of the control points.
    /// 3. Else one control point for each type of the data (an unsigned compare) that is 0 thru 5, but not 6 and the
    ///    others, for `interp_n` of the data with `INTERP_N`, else for the number of the conditions of the node data.
    /// 4. If the node data has `PERIODICITY`, a periodic spline adds its degree: with `PERIODICITY` in the data, the
    ///    periodicity 1 adds the degree and 0 adds nothing, and else the spline adds the degree if it is periodic
    ///    (slot 70). The degree is the degree of the data with `DEGREE`, else the order of the spline (slot 140) − 1.
    ///
    /// The branch of `splines_450` (manager globals +249) does not occur: refer to
    /// [`super::spline_interp::SPLINES_450`].
    pub(crate) fn new_n_control_points(&self, g: Id<GNode>, data: &SplineInput<'_>) -> i32 {
        let spline = self.spline(g);
        let m = data.mask;
        let n = i32::try_from(spline.control_nodes.len()).expect("the control points of a spline fit an int");
        if spline.mask & CP_N != 0 || m & CP_N != 0 {
            return if m & CP_N != 0 { data.cp_n } else { n };
        }
        if m & INTERP_TYPES == 0 {
            return n;
        }
        let count = if m & INTERP_N != 0 {
            data.interp_n
        } else {
            let owner = self.split_original(g);
            i32::try_from(self.spline(owner).conditions.len()).expect("the conditions of a spline fit an int")
        };
        let count = usize::try_from(count).unwrap_or(0);
        let points: i32 = data.interp.types[..count]
            .iter()
            .map(|&kind| i32::from(kind as u32 <= 5))
            .sum();
        if spline.mask & PERIODICITY == 0 {
            return points;
        }
        let periodic = if m & PERIODICITY != 0 && matches!(data.periodicity, 0 | 1) {
            data.periodicity == 1
        } else {
            spline.periodic
        };
        if !periodic {
            return points;
        }
        let degree = if m & DEGREE != 0 {
            data.degree
        } else {
            i32::try_from(spline.curve.degree).expect("the degree of a spline fits an int")
        };
        points + degree
    }

    /// The [`SplineInfo`] of the journal lines of `DCM_update_spline` (0x39d3b0) for the g node `g` and the data:
    /// `None` if `g` is not a spline (slot 58 of the node gives no spline node data). O(m) in the m conditions.
    #[must_use]
    pub fn spline_info(&self, g: Id<GNode>, data: &SplineInput<'_>) -> Option<SplineInfo> {
        let spline = self.geometry(g).spline.as_deref()?;
        Some(SplineInfo {
            order: i32::try_from(spline.curve.degree + 1).expect("the order of a spline fits an int"),
            periodic: spline.periodic,
            control_points: self.new_n_control_points(g, data),
            conditions: i32::try_from(spline.conditions.len()).expect("the conditions of a spline fit an int"),
        })
    }

    /// The three numbers that the first journal line of `DCM_enquire_spline` (0x39db60) writes after the g node, from
    /// the spline node data of slot 59 of the node: `n_control_points` (slot 23, +328), `n_interp_conditions` (slot
    /// 54), and the order of the spline (slot 140 with `false`) − 1. `None` if `g` is not a spline (slot 59 gives no
    /// node data): the line then writes −1 three times. An application spline is not a split child, thus the
    /// conditions are the conditions of its own list. O(1).
    #[must_use]
    pub fn enquiry_journal_counts(&self, g: Id<GNode>) -> Option<[i32; 3]> {
        let spline = self.geometry(g).spline.as_deref()?;
        let int = |value: usize| i32::try_from(value).expect("a count of a spline fits an int");
        Some([
            int(spline.control_nodes.len()),
            int(spline.conditions.len()),
            int(spline.curve.degree),
        ])
    }

    /// `DCM2_spline_g_node_data::external_interpolation_points()` (0x9903f0) of the spline `g`: `true` if the g node
    /// of a condition `ic_node(i)` is not null and not a system node (slot 55). The conditions of a split child come
    /// from its original. O(m) in the m conditions.
    pub(crate) fn external_interpolation_points(&self, g: Id<GNode>) -> bool {
        let owner = self.split_original(g);
        (0..self.spline(owner).conditions.len())
            .any(|i| self.ic_node(owner, i).g_node.is_some_and(|ic| !self.system_node(ic)))
    }

    /// `DCM2_idimension_system::replace_spline(g, data)` (0x997690) or `update_spline(g, data)` (0x99e0c0) in the
    /// partition `p`. Return the status and the second mask. O(n m) for n new and m old control points.
    ///
    /// 1. With data and a mask that is not 0: [`Self::check_bs_data_arrays`] and [`Self::check_spline_update_data`].
    ///    A failure gives `BAD_DATA`. Then `reset(0, 0, 1, 0)`.
    /// 2. The node data: refer to [`Self::write_spline_data`].
    /// 3. `update_spline` only: `initialise_caches` (0x5dbf80) if "previous" has a different number of points.
    ///
    /// # Panics
    ///
    /// For a null data pointer or a mask of 0 (the change with no data), and for the stops of the called functions
    /// (task B.3).
    fn change_spline_in(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        data: Option<&SplineInput<'_>>,
        kind: DataChange,
    ) -> (BsStatus, u32) {
        let data = data
            .filter(|data| data.mask != 0)
            .expect("the change of a spline with no data (a null pointer or the mask 0) comes with task B.3");
        let mut bad = 0;
        if !Self::check_bs_data_arrays(data, &mut bad) || !self.check_spline_update_data(g, data, &mut bad) {
            return (BsStatus::BadData, bad);
        }
        self.reset(p, true);
        self.write_spline_data(g, data, kind);
        if kind == DataChange::Update {
            let spline = self.spline_mut(g);
            if spline.previous.points.len() != spline.control_nodes.len() {
                spline.previous = spline.curve.clone();
                spline.inter = spline.curve.clone();
            }
        }
        (BsStatus::Ok, bad)
    }

    /// `check_bs_data_arrays(data, false)` (0x987fc0): each mask bit of a pointer field with a null pointer goes into
    /// `bad`, and the result is `false`. The bits in their sequence: refer to `ARRAY_BITS`. O(1).
    fn check_bs_data_arrays(data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let missing = missing_arrays(data.mask, data.given);
        *bad |= missing;
        missing == 0
    }

    /// `check_spline_update_data(node data, data, splines_450, false)` (0x996600) of the spline `g`: `true` if the
    /// data can change the node data. Each bad field writes its bits into `bad`, and some tests write `bad` with no
    /// OR. O(n + m) in the control points and the m conditions.
    ///
    /// The fields of the data come first, and each field that is not in the mask comes from the node data. The tests,
    /// in the sequence of the original:
    ///
    /// 1. The rigidity `UNI_SCALABLE` or `BI_SCALABLE` needs `SCALE_DIRECTION`, else `false` with no bit.
    /// 2. A change of the periodicity of a spline with external interpolation points needs `INTERP_G_NODES` or
    ///    `INTERP_PARAMETERS`.
    /// 3. `RATIONALITY` needs control g nodes or vectors in the data or the node data, a rational spline needs the
    ///    weights, and the weights need a rational spline.
    /// 4. `DEGREE` with control points and no `INTERP_N`, `KNOT_VECTOR`, or `CP_N`: `cp_n + degree + 1` must not be
    ///    the old number of knots.
    /// 5. The dependence `INTERP` with `CP_N` needs `INTERP_N`. `CP_N` or `INTERP_N` must be in the node data.
    /// 6. `CP_N` needs `RATIONALITY`, the knots of the new number of control points ([`check_knot_vector`]), and a
    ///    rational spline needs the weights.
    /// 7. The interpolation conditions: refer to [`Self::check_interp_update`].
    /// 8. Weights with no rational spline give `CP_WEIGHTS | RATIONALITY`. Then [`Self::check_data`].
    pub(crate) fn check_spline_update_data(&self, g: Id<GNode>, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let spline = self.spline(g);
        let m = data.mask;
        let old = spline.mask;
        let any = m | old;
        let weights = m & CP_WEIGHTS != 0;
        if m & RIGIDITY != 0 && matches!(data.rigidity, 2 | 4) && m & SCALE_DIRECTION == 0 {
            return false;
        }
        let mut periodic = spline.periodic;
        if m & PERIODICITY != 0 && (data.periodicity == 1) != periodic {
            periodic = data.periodicity == 1;
            if self.external_interpolation_points(g) && m & (INTERP_PARAMETERS | INTERP_G_NODES) == 0 {
                *bad |= INTERP_PARAMETERS | PERIODICITY;
                return false;
            }
        }
        let mut rational = spline.rational;
        if m & RATIONALITY != 0 {
            if any & (CP_G_NODES | CP_VECTORS) == 0 {
                *bad |= RATIONALITY;
                return false;
            }
            rational = data.rationality == 1;
            if rational != weights {
                *bad |= CP_WEIGHTS | RATIONALITY;
                return false;
            }
        }
        let order = i32::try_from(spline.curve.degree + 1).expect("the order of a spline fits an int");
        let n = i32::try_from(spline.control_nodes.len()).expect("the control points of a spline fit an int");
        let knot_count = order + n;
        let mut degree = order - 1;
        if m & DEGREE != 0 {
            degree = data.degree;
            if any & (CP_G_NODES | CP_VECTORS) != 0
                && m & (INTERP_N | KNOT_VECTOR | CP_N) == 0
                && data.cp_n + data.degree + 1 == knot_count
            {
                *bad |= KNOT_VECTOR | DEGREE;
                return false;
            }
        }
        let control_form = any & CP_N != 0;
        if m & DEPENDENCE != 0 && data.dependence == 1 && control_form && m & INTERP_N == 0 {
            *bad |= DEPENDENCE | CP_N;
            return false;
        }
        if m & CP_N != 0 && spline.dependence == 1 && (m & DEPENDENCE == 0 || data.dependence == 0) && m & INTERP_N != 0
        {
            *bad |= DEPENDENCE | CP_N;
            return false;
        }
        if old & (INTERP_N | CP_N) == 0 {
            *bad |= INTERP_N | CP_N;
            return false;
        }
        let new_n = self.new_n_control_points(g, data);
        if m & CP_N != 0 {
            if any & RATIONALITY == 0 {
                *bad |= RATIONALITY;
                return false;
            }
            if any & (CP_G_NODES | CP_VECTORS) != 0 {
                if m & (CP_G_NODES | CP_VECTORS) == 0 {
                    *bad |= CP_G_NODES | CP_VECTORS | CP_N;
                    return false;
                }
                if rational && !weights {
                    *bad |= CP_WEIGHTS | RATIONALITY;
                    return false;
                }
                if m & KNOT_VECTOR == 0 && degree + new_n + 1 != knot_count {
                    *bad |= KNOT_VECTOR | CP_N;
                    return false;
                }
            }
        }
        if m & KNOT_VECTOR != 0 {
            let order = if m & DEGREE != 0 { data.degree + 1 } else { order };
            if !check_knot_vector(order, order + new_n, data.knots, self.globals.resolutions.relative) {
                *bad |= KNOT_VECTOR;
                return false;
            }
        }
        let Some(n_interp) = self.check_interp_update(g, data, periodic, bad) else {
            return false;
        };
        if !rational && weights {
            *bad |= CP_WEIGHTS | RATIONALITY;
            return false;
        }
        if m & (INTERP_TYPES | INTERP_PARAMETERS) != 0 && !super::spline_interp::SPLINES_450 {
            let types = (m & INTERP_TYPES != 0).then_some(data.interp.types);
            if !self.update_groups_ok(g, data, n_interp, types, bad) {
                return false;
            }
        }
        let check = super::spline::CheckData {
            interp: !control_form,
            periodic,
            degree,
            cp_n: new_n,
            interp_n: n_interp,
            node: Some(g),
        };
        self.check_data(&check, data, bad)
    }

    /// The tests of the interpolation conditions in `check_spline_update_data` (0x996600, the decompiled lines 223
    /// thru 504). Return the number of the conditions, or `None` for bad data. O(m) in the m conditions.
    ///
    /// The number is `interp_n` of the data with `INTERP_N`, else the number of the conditions of the node data. A
    /// parameter, a type, and the dependence come from the data with their bits, else from the node data (`ic_node`).
    ///
    /// 1. With `INTERP_N`, conditions, and g nodes or vectors in the data or the node data: the data needs its g nodes
    ///    or vectors (else `INTERP_N | INTERP_G_NODES | INTERP_VECTORS`) and the parameters (else `INTERP_N |
    ///    INTERP_PARAMETERS`).
    /// 2. A parameterisation rule (2 thru 4) needs conditions, g nodes or vectors in the data if the node data has none
    ///    or the number grows, the parameters if the number grows, the dependence `INTERP`, and the types if the number
    ///    grows. These tests write the second mask with no OR.
    /// 3. With the rule, the first condition must be a point (the type 0 or 1, an unsigned compare), or a later
    ///    condition at its parameter (in (|t| + 1) tol) must have an odd type. A spline that is not periodic tests
    ///    the last condition in the same way, from the end. A failure writes `INTERP_TYPES | PARAMETERISATION`.
    fn check_interp_update(&self, g: Id<GNode>, data: &SplineInput<'_>, periodic: bool, bad: &mut u32) -> Option<i32> {
        let spline = self.spline(g);
        let owner = self.split_original(g);
        let m = data.mask;
        let tol = self.globals.resolutions.relative;
        let old_count =
            i32::try_from(self.spline(owner).conditions.len()).expect("the conditions of a spline fit an int");
        let nodes_any = (m | spline.mask) & (INTERP_G_NODES | INTERP_VECTORS) != 0;
        let nodes_new = m & (INTERP_G_NODES | INTERP_VECTORS) != 0;
        let params = m & INTERP_PARAMETERS != 0;
        let mut count = old_count;
        if m & INTERP_N != 0 {
            count = data.interp_n;
            if count > 0 && nodes_any {
                if !nodes_new {
                    *bad |= INTERP_N | INTERP_G_NODES | INTERP_VECTORS;
                    return None;
                }
                if !params {
                    *bad |= INTERP_N | INTERP_PARAMETERS;
                    return None;
                }
            }
        }
        let parameterisation = if m & PARAMETERISATION != 0 {
            data.parameterisation
        } else {
            spline.parameterisation
        };
        if !(2..=4).contains(&parameterisation) {
            return Some(count);
        }
        if count == 0 {
            *bad = INTERP_N | PARAMETERISATION;
            return None;
        }
        let more = count > old_count;
        if !nodes_any || more {
            if !nodes_new {
                *bad = INTERP_G_NODES | INTERP_VECTORS | PARAMETERISATION;
                return None;
            }
            if !params && more {
                *bad = INTERP_PARAMETERS | PARAMETERISATION;
                return None;
            }
        }
        let dependence = if m & DEPENDENCE != 0 {
            data.dependence
        } else {
            spline.dependence
        };
        if dependence != 1 {
            *bad = DEPENDENCE | PARAMETERISATION;
            return None;
        }
        let typed = m & INTERP_TYPES != 0;
        let rule_failed = |bad: &mut u32| {
            *bad = INTERP_TYPES | PARAMETERISATION;
            None
        };
        if more && !typed {
            return rule_failed(bad);
        }
        let parameter = |i: usize| {
            if params {
                data.interp.parameters[i]
            } else {
                self.ic_node(owner, i).parameter
            }
        };
        let kind = |i: usize| {
            if typed {
                data.interp.types[i] as u32
            } else {
                self.ic_node(owner, i).kind as u32
            }
        };
        let n = usize::try_from(count).unwrap_or(0);
        // A condition that is not a point needs a later (or for the end, an earlier) condition with an odd type at
        // its parameter. The compares are `comisd` with `ja`: a NaN is in the tolerance.
        let near_odd = |end: usize, others: &mut dyn Iterator<Item = usize>| {
            let t = parameter(end);
            let accuracy = t.abs() * tol + tol;
            for i in others {
                if (t - parameter(i)).abs() > accuracy {
                    return false;
                }
                if kind(i) & 1 != 0 {
                    return true;
                }
            }
            false
        };
        if kind(0) > 1 && !near_odd(0, &mut (1..n)) {
            return rule_failed(bad);
        }
        if !periodic && kind(n - 1) > 1 && !near_odd(n - 1, &mut (0..n - 1).rev()) {
            return rule_failed(bad);
        }
        Some(count)
    }

    /// The groups of equal parameters in `check_spline_update_data` (0x996600, the decompiled lines 588 thru 680). A
    /// group holds the next conditions with a parameter at most t + (|t| + 1) tol, with the parameter t of its first
    /// condition. Each `CURVATURE` (4), or a number of `DERIV1_DIR` (5) conditions that is not the number of
    /// `DERIV1_LEN` (6) conditions, gives `INTERP_TYPES` and `false`. O(m) in the m conditions.
    ///
    /// The parameters come from the data with `INTERP_PARAMETERS`, else from the node data. The types come from
    /// `types`, else from the node data if it has `INTERP_N` and the condition, else the type does not count.
    fn update_groups_ok(
        &self,
        g: Id<GNode>,
        data: &SplineInput<'_>,
        count: i32,
        types: Option<&[i32]>,
        bad: &mut u32,
    ) -> bool {
        let owner = self.split_original(g);
        let old = &self.spline(owner).conditions;
        let tol = self.globals.resolutions.relative;
        let node_types = self.spline(g).mask & INTERP_N != 0;
        let parameter = |i: usize| {
            if data.mask & INTERP_PARAMETERS != 0 {
                data.interp.parameters[i]
            } else {
                self.ic_node(owner, i).parameter
            }
        };
        let kind = |i: usize| match types {
            Some(types) => Some(types[i]),
            None if node_types && i < old.len() => Some(self.ic_node(owner, i).kind),
            None => None,
        };
        let n = usize::try_from(count).unwrap_or(0);
        let mut i = 0;
        while i < n {
            let t = parameter(i);
            let end = t + (t.abs() + 1.0) * tol;
            let (mut curvatures, mut directions, mut lengths) = (0, 0, 0);
            let mut j = i;
            while j < n {
                // A NaN parameter stays in the group: the original tests `t > end`.
                let beyond = parameter(j) > end;
                if beyond {
                    break;
                }
                match kind(j) {
                    Some(4) => {
                        curvatures += 1;
                        if j + 1 >= n {
                            *bad |= INTERP_TYPES;
                            return false;
                        }
                    }
                    Some(5) => directions += 1,
                    Some(6) => lengths += 1,
                    _ => {}
                }
                j += 1;
            }
            if curvatures > 0 || directions != lengths {
                *bad |= INTERP_TYPES;
                return false;
            }
            i = j;
        }
        true
    }

    /// The copy of the data into the node data of the spline `g`: `DCM2_spline_g_node_data::update_spline(data, a2)`
    /// (0x99c9f0) for [`DataChange::Add`] and [`DataChange::Update`], and `replace_spline(data, false)` (0x991be0) for
    /// [`DataChange::Replace`]. O(n m) for n new and m old control points.
    ///
    /// 1. The rigidity: `set_scalability` gives 1, 2, and 3 for SCALABLE, UNI_SCALABLE, and BI_SCALABLE. Only
    ///    `update_spline` also gives 0 for RIGID and FLEXIBLE.
    /// 2. The periodicity, the rationality, the dependence, the solving mode, the parameterisation, and the order
    ///    (degree + 1) come from the data if the mask has their bits. Else the old values stay. Only `replace_spline`
    ///    writes the dependence `CP` if the old mask has `DEPENDENCE` and the new mask has not.
    /// 3. The weights of the data (`CP_WEIGHTS`), else the old weights of a rational spline, else 1.0. The knots of
    ///    the data.
    /// 4. The two links of each old control point that is not null go: the spline loses the point, then the point
    ///    loses the spline. `replace_spline` does this only if the old mask has `CP_G_NODES`.
    /// 5. The control point infos (+320) get the new number. `replace_spline` writes zero into each info (the bonds
    ///    go), and `update_spline` keeps the infos that stay.
    /// 6. Each new control g node: slot 45 (`update_cache(0, 1, 1, 0)`, which calls `point_point`), the two links
    ///    ([`Self::add_application_g_node`]: the spline gets the point, then the point gets the spline), and its
    ///    cached position (slot 50).
    /// 7. `get_control_point_vectors` (0x98b260): if the old curve has the new number of control points, each vector
    ///    is the old control point (w x, w y) / w (`spline_control_point(i, false, true)`, 0x5db040, `divpd` if w >
    ///    0, else (0, 0)).
    /// 8. The mask: `replace_spline` writes the new mask, and `update_spline` adds its bits.
    ///    `solve_interp_conditions` with no condition gives `OK`. `update_spline_geometry` (0x5dbd20) makes the curve
    ///    with the control points (w x, w y, w) and the limits. Only the add reloads the other curves (the argument
    ///    a2 of `update_dcm_spline_geometry`, 0x5db6f0): "previous" and "inter" get the new curve.
    ///
    /// # Panics
    ///
    /// For data with no knots, for the old weights of a rational spline with more control points, for control vectors
    /// with no control g node (`find_initial_control_points`), for control g nodes with control vectors, for a null
    /// control g node (the interpolation of the missing vectors), and for an internal control point (slot 55): these
    /// paths come with task B.3. Also for a knot array with less than cp_n + degree + 1 values: the original reads
    /// after the end of the array of the caller.
    pub(crate) fn write_spline_data(&mut self, g: Id<GNode>, data: &SplineInput<'_>, kind: DataChange) {
        let m = data.mask;
        let old = self.spline(g).clone();
        assert!(
            m & INTERP_N == 0 && old.conditions.is_empty(),
            "update_spline (0x99c9f0) and replace_spline (0x991be0) of a spline with interpolation conditions come \
             with task B.3"
        );
        let mut spline = old.clone();
        if m & RIGIDITY != 0 {
            spline.rigidity = data.rigidity;
            spline.scalability = match (data.rigidity, kind) {
                (1, _) => 1,
                (2, _) => 2,
                (4, _) => 3,
                (0 | 3, DataChange::Add | DataChange::Update) => 0,
                _ => spline.scalability,
            };
        }
        // The old value is slot 70 of the spline (+560, the byte +424 "limited") negated.
        let periodic = if m & PERIODICITY != 0 {
            data.periodicity == 1
        } else {
            old.periodic
        };
        assert!(
            m & CP_FREEDOMS == 0,
            "update_spline (0x99c9f0) with CP_FREEDOMS (also replace_spline, 0x991be0) comes with task B.3"
        );
        // Slot 139 (`spline_rational`) gives the flag of the last copy, not the rational flag of the curve.
        let rational = if m & RATIONALITY != 0 {
            data.rationality == 1
        } else {
            old.rational
        };
        spline.rational = rational;
        if m & DEPENDENCE != 0 {
            spline.dependence = data.dependence;
        } else if kind == DataChange::Replace && old.mask & DEPENDENCE != 0 {
            spline.dependence = 0;
        }
        if m & SOLVING_MODE != 0 {
            spline.solving_mode = data.solving_mode;
        }
        if m & PARAMETERISATION != 0 {
            spline.parameterisation = data.parameterisation;
        }
        let degree = if m & DEGREE != 0 {
            usize::try_from(data.degree).expect("check_data gives a positive degree")
        } else {
            old.curve.degree
        };
        let n = if m & CP_N != 0 {
            usize::try_from(data.cp_n).expect("check_data gives cp_n > 0")
        } else {
            old.control_nodes.len()
        };
        let weights: Vec<f64> = if m & CP_WEIGHTS != 0 {
            data.cp_weights[..n].to_vec()
        } else if rational {
            assert!(
                n <= old.curve.points.len(),
                "the old weights of a rational spline with more control points come with task B.3"
            );
            old.curve.points[..n].iter().map(|point| point[2]).collect()
        } else {
            vec![1.0; n]
        };
        assert!(
            m & KNOT_VECTOR != 0,
            "the copy of the data of a spline with no knots (0x99c9f0, 0x991be0) comes with task B.3"
        );
        // The original copies cp_n + degree + 1 knots (0x99c9f0 decompiled line 683), also for a periodic spline.
        assert!(
            data.knots.len() > n + degree,
            "the knot vector of the data has {} values, but the spline needs cp_n + degree + 1 = {}: the original \
             reads the values after the end of the array (update_spline, 0x99c9f0)",
            data.knots.len(),
            n + degree + 1
        );
        let knots = data.knots[..n + degree + 1].to_vec();
        if kind != DataChange::Replace || old.mask & CP_G_NODES != 0 {
            for i in 0..old.control_nodes.len() {
                if let Some(cp) = self.control_point(g, i) {
                    self.remove_application_g_node(g, cp);
                    self.remove_application_g_node(cp, g);
                }
            }
        }
        if kind == DataChange::Replace {
            spline.control_nodes = vec![None; n];
            spline.control_bonds = vec![None; n];
        } else {
            spline.control_nodes.resize(n, None);
            spline.control_bonds.resize(n, None);
        }
        let mut vectors: Vec<[f64; 2]> = vec![[0.0, 0.0]; n];
        if m & CP_G_NODES == 0 {
            assert!(
                m & CP_VECTORS != 0,
                "find_initial_control_points (0x99c9f0, 0x991be0) comes with task B.3"
            );
            vectors.copy_from_slice(&data.cp_vectors[..n]);
        } else {
            assert!(
                m & CP_VECTORS == 0,
                "the copy of control g nodes with control vectors (0x99c9f0, 0x991be0) comes with task B.3"
            );
            for (i, vector) in vectors.iter_mut().enumerate() {
                let cp = data.cp_g_nodes[i].expect(
                    "a null control g node of a spline (get_control_point_vectors, 0x98b260) comes with task B.3",
                );
                spline.control_nodes[i] = Some(cp);
                self.update_g_cache(cp, true, 0);
                self.add_application_g_node(g, cp);
                self.add_application_g_node(cp, g);
                *vector = if self.system_node(cp) {
                    // Slot 50 (`point_value(true)`) of an internal point: the step 9 writes the vector into it.
                    let view = self.bond_globals().view;
                    let p = self.bond_geometry(cp).value(&view);
                    [p.x, p.y]
                } else {
                    self.control_point_position(cp)
                };
            }
            if old.curve.points.len() == n {
                for (vector, &[wx, wy, w]) in vectors.iter_mut().zip(&old.curve.points) {
                    *vector = if w > 0.0 { [wx / w, wy / w] } else { [0.0, 0.0] };
                }
            }
        }
        spline.mask = if kind == DataChange::Replace {
            m
        } else {
            spline.mask | m
        };
        spline.update_spline_geometry(periodic, degree, knots, &vectors, &weights, kind == DataChange::Add);
        let nodes = spline.control_nodes.clone();
        self.geometry_mut(g).spline = Some(Box::new(spline));
        // Each control g node for which slot 55 (`system(false)`) is true gets its vector: a `DCM2_point` of the
        // vector and slot 176 of the geometry (`DCM2_point::new_value`, 0x5b0780, the cached point +392).
        for (i, cp) in nodes.into_iter().enumerate() {
            let Some(cp) = cp else { continue };
            if self.system_node(cp) {
                let [x, y] = vectors[i];
                self.geometry_mut(cp).cached = Some(crate::model::geometry::GeometryValue::Point {
                    position: d3u::geom::Vec2::new(x, y),
                });
            }
        }
    }

    /// `DCM_spline_parameter_limits(ds, g, min, max)` (0x39a720): the C++ method (0x39e350), the manager (0x68de80), and
    /// the partition (0x98b9e0). Return the status and the limits (lo, hi) of the spline `g`. O(1).
    ///
    /// A g node that is not a spline gives `NOT_A_SPLINE` and no limits. The C function gives `BAD_DATA` for a null g
    /// node. The partition disables the extensions (`DCM2_disable_parametric_extensions`), and then slot 68
    /// (`DCM2_spline::external_parameter_limits`, 0x5dc0d0) writes the knot p into `min` and the knot n − p − 1 of the
    /// "app-spl" into `max`, for the degree p and the n knots. The extensions of an application spline are null.
    #[must_use]
    pub fn spline_parameter_limits(&self, g: Id<GNode>) -> (BsStatus, Option<(f64, f64)>) {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return (BsStatus::NotASpline, None);
        }
        let curve = &self.spline(g).curve;
        let (k, p) = (&curve.knots, curve.degree);
        (BsStatus::Ok, Some((k[p], k[k.len() - p - 1])))
    }

    /// `DCM2_g_node::remove_application_g_node(b)` (slot 155, 0x5e7300) and `DCM2_g_node_origins` (0x279320): remove
    /// the first entry `b` from the application g list of `a`, and keep the order of the other entries. O(n) in the
    /// list.
    pub(crate) fn remove_application_g_node(&mut self, a: Id<GNode>, b: Id<GNode>) {
        let list = &mut self.g_nodes[a].app_g_nodes;
        if let Some(i) = list.iter().position(|&x| x == b) {
            list.remove(i);
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The cubic knots of `b3_comsol_replace_spline` for four control points.
    const FOUR: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    /// The cubic knots for five control points.
    const FIVE: [f64; 9] = [0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];

    /// The data of the COMSOL form (mask 0x3c7, FLEXIBLE, degree 3) with the control g nodes `cp`.
    fn data<'a>(knots: &'a [f64], cp: &'a [Option<Id<GNode>>]) -> SplineInput<'a> {
        SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 3,
            cp_n: i32::try_from(cp.len()).expect("a small count"),
            knots,
            cp_g_nodes: cp,
            ..SplineInput::default()
        }
    }

    /// The model of `b3_comsol_replace_spline`: the points 1 thru 4 and 6, and the spline 5 with the points 1 thru 4.
    /// Return the system, the spline, and the five points in the sequence 1, 2, 3, 4, 6.
    fn model() -> (System<TestApp>, Id<GNode>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        let points = [
            (1, [0.0, 0.0]),
            (2, [1.0, 2.0]),
            (3, [3.0, 2.0]),
            (4, [4.0, 0.0]),
            (6, [2.0, 3.0]),
        ];
        for (id, p) in points {
            app.shapes.insert(id, Shape::Point(p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let nodes: Vec<_> = points
            .iter()
            .map(|&(id, _)| s.add_g(AppPtr::from_addr(id)).expect("a point"))
            .collect();
        let cp: Vec<_> = nodes[..4].iter().copied().map(Some).collect();
        let g = s
            .add_spline_g(AppPtr::from_addr(5), &data(&FOUR, &cp))
            .node
            .expect("a spline");
        s.app.take_log();
        (s, g, nodes)
    }

    /// Return the value of the spline `g` at `t` as bits.
    fn bits_at(s: &System<TestApp>, g: Id<GNode>, t: f64) -> Vec<[u64; 2]> {
        let (_, pairs) = s.spline_evaluator(g, t, 2, 0);
        pairs.iter().map(|[x, y]| [x.to_bits(), y.to_bits()]).collect()
    }

    #[test]
    fn the_add_reloads_previous_and_inter() {
        let (s, g, _) = model();
        let spline = s.spline(g);
        assert_eq!(spline.previous, spline.curve);
        assert_eq!(spline.inter, spline.curve);
    }

    #[test]
    fn a_replace_with_the_same_points_reads_them_and_keeps_the_curve() {
        let (mut s, g, p) = model();
        let before = bits_at(&s, g, 0.5);
        let cp: Vec<_> = p[..4].iter().copied().map(Some).collect();
        let changed = s.replace_spline(g, Some(&data(&FOUR, &cp)));
        assert_eq!(
            changed,
            SplineChange {
                status: BsStatus::Ok,
                bad_mask: Some(0)
            }
        );
        assert_eq!(
            s.app.take_log(),
            ["point_point(1)", "point_point(2)", "point_point(3)", "point_point(4)"]
        );
        assert_eq!(bits_at(&s, g, 0.5), before);
        assert_eq!(s.g_nodes[g].app_g_nodes, p[..4]);
        assert!(p[..4].iter().all(|&cp| s.g_nodes[cp].app_g_nodes == [g]));
    }

    #[test]
    fn a_replace_with_five_points_reads_the_points_and_keeps_previous() {
        let (mut s, g, p) = model();
        let cp = [Some(p[0]), Some(p[1]), Some(p[4]), Some(p[2]), Some(p[3])];
        let changed = s.replace_spline(g, Some(&data(&FIVE, &cp)));
        assert_eq!(changed.status, BsStatus::Ok);
        let spline = s.spline(g);
        assert_eq!(spline.curve.points[2], [2.0, 3.0, 1.0]);
        assert_eq!(
            spline.previous.points.len(),
            4,
            "the replace does not reload the other curves"
        );
        assert!(spline.control_bonds.iter().all(Option::is_none));
        // The record of `b3_comsol_replace_spline` gives these values at 0.25.
        let bits = |x: f64, y: f64| [x.to_bits(), y.to_bits()];
        assert_eq!(
            bits_at(&s, g, 0.25),
            [bits(1.1875, 2.0), bits(3.75, 4.5), bits(-6.0, -24.0)]
        );
        assert_eq!(s.g_nodes[p[4]].app_g_nodes, [g]);
    }

    #[test]
    fn an_update_with_the_same_count_keeps_the_old_vectors_and_reloads_previous() {
        let (mut s, g, p) = model();
        let five = [Some(p[0]), Some(p[1]), Some(p[4]), Some(p[2]), Some(p[3])];
        let _ = s.replace_spline(g, Some(&data(&FIVE, &five)));
        let before = bits_at(&s, g, 0.25);
        let other = [Some(p[0]), Some(p[4]), Some(p[1]), Some(p[2]), Some(p[3])];
        s.app.take_log();
        let changed = s.update_spline(g, Some(&data(&FIVE, &other)));
        assert_eq!(changed.status, BsStatus::Ok);
        assert_eq!(s.app.take_log().len(), 5);
        assert_eq!(bits_at(&s, g, 0.25), before);
        let spline = s.spline(g);
        assert_eq!(spline.control_nodes, other);
        assert_eq!(spline.previous, spline.curve, "initialise_caches reloads previous");
    }

    #[test]
    fn a_missing_knot_array_gives_bad_data_and_its_bit() {
        let (mut s, g, p) = model();
        let cp: Vec<_> = p[..4].iter().copied().map(Some).collect();
        let input = SplineInput {
            given: CP_G_NODES,
            ..data(&FOUR, &cp)
        };
        let changed = s.replace_spline(g, Some(&input));
        assert_eq!(
            changed,
            SplineChange {
                status: BsStatus::BadData,
                bad_mask: Some(KNOT_VECTOR)
            }
        );
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_point_is_not_a_spline_and_keeps_the_second_mask() {
        let (mut s, _, p) = model();
        let changed = s.update_spline(p[0], None);
        assert_eq!(
            changed,
            SplineChange {
                status: BsStatus::NotASpline,
                bad_mask: None
            }
        );
    }

    #[test]
    fn the_old_control_point_of_a_vector_with_no_weight_is_zero() {
        let (mut s, g, p) = model();
        s.spline_mut(g).curve.points[1] = [5.0, 5.0, 0.0];
        let cp: Vec<_> = p[..4].iter().copied().map(Some).collect();
        let _ = s.update_spline(g, Some(&data(&FOUR, &cp)));
        assert_eq!(s.spline(g).curve.points[1], [0.0, 0.0, 1.0]);
    }

    #[test]
    #[should_panic(expected = "the copy of the data of a spline with no knots")]
    fn a_part_of_the_fields_with_no_knots_passes_the_check_and_stops_in_the_copy() {
        let (mut s, g, p) = model();
        let cp: Vec<_> = p[..4].iter().copied().map(Some).collect();
        let input = SplineInput {
            mask: 0x341,
            ..data(&FOUR, &cp)
        };
        let _ = s.replace_spline(g, Some(&input));
    }

    #[test]
    fn the_parameter_limits_are_the_knots_of_the_degree() {
        let (mut s, g, p) = model();
        assert_eq!(s.spline_parameter_limits(g), (BsStatus::Ok, Some((0.0, 1.0))));
        let knots = [0.0, 0.0, 0.0, 0.0, 0.5, 2.0, 2.0, 2.0, 3.0];
        let cp = [Some(p[0]), Some(p[1]), Some(p[4]), Some(p[2]), Some(p[3])];
        let _ = s.replace_spline(g, Some(&data(&knots, &cp)));
        assert_eq!(s.spline_parameter_limits(g), (BsStatus::Ok, Some((0.0, 2.0))));
        assert_eq!(s.spline_parameter_limits(p[0]), (BsStatus::NotASpline, None));
    }

    #[test]
    #[should_panic(expected = "the change of a spline with no data")]
    fn a_change_with_no_data_stops() {
        let (mut s, g, _) = model();
        let _ = s.replace_spline(g, None);
    }
}
