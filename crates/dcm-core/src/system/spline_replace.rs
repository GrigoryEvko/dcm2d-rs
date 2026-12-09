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

/// The mask bits that a change of the port must give: the data of a full spline of the control point form.
const FULL: u32 = RIGIDITY | PERIODICITY | RATIONALITY | DEGREE | KNOT_VECTOR | CP_N;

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
    /// 4. `merge_spline_idimension_systems` (0x68d350): the partition of the spline merges with the partition of each
    ///    control g node that is not null, for the new number of control points (`new_n_control_points`, 0x98cc90).
    /// 5. The delete of the two checkers (manager +2184 and +2192).
    /// 6. The partition: refer to [`Self::change_spline_in`].
    ///
    /// # Panics
    ///
    /// For the interpolation g nodes and v nodes, and for the stops of [`Self::change_spline_in`] (task B.3).
    fn change_spline(&mut self, g: Id<GNode>, data: Option<&SplineInput<'_>>, kind: DataChange) -> SplineChange {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return SplineChange {
                status: BsStatus::NotASpline,
                bad_mask: None,
            };
        }
        let mut p = self.partition_of(g);
        if let Some(data) = data {
            assert!(
                data.mask & data.given & (INTERP_G_NODES | INTERP_V_NODES) == 0,
                "the interpolation g nodes and v nodes of merge_spline_idimension_systems (0x68d350) come with task B.3"
            );
            if data.mask & data.given & CP_G_NODES != 0 {
                let n = usize::try_from(self.new_n_control_points(g, data)).unwrap_or(0);
                for &cp in data.cp_g_nodes.iter().take(n).flatten() {
                    let q = self.partition_of(cp);
                    p = self.merge(p, q);
                }
            }
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let (status, bad) = self.change_spline_in(p, g, data, kind);
        SplineChange {
            status,
            bad_mask: data.map(|_| bad),
        }
    }

    /// `DCM2_spline_g_node_data::new_n_control_points(data)` (0x98cc90) of the spline `g`: `cp_n` of the data with the
    /// mask bit `CP_N`, else the number of the control points. O(1).
    ///
    /// # Panics
    ///
    /// For the interpolation types (the mask bit `INTERP_TYPES` without `CP_N`, task B.3).
    fn new_n_control_points(&self, g: Id<GNode>, data: &SplineInput<'_>) -> i32 {
        let spline = self.spline(g);
        if data.mask & CP_N != 0 {
            return data.cp_n;
        }
        assert!(
            spline.mask & CP_N != 0 || data.mask & INTERP_TYPES == 0,
            "new_n_control_points (0x98cc90) of the interpolation types comes with task B.3"
        );
        i32::try_from(spline.control_nodes.len()).expect("the control points of a spline fit an int")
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
        if !Self::check_bs_data_arrays(data, &mut bad) || !self.check_spline_update_data(data, &mut bad) {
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

    /// `check_spline_update_data(node data, data, splines_450, false)` (0x996600) for the data of a full spline: the
    /// result of `is_spline` (0x99a040) on the data. O(n) in the control points.
    ///
    /// From a read of the original: the function tests the new fields against the fields of the node data. For data
    /// with all the bits of a full spline of the control point form (RIGIDITY, PERIODICITY, RATIONALITY, DEGREE,
    /// KNOT_VECTOR, and CP_N), each field comes from the data. Measured in `b3_comsol_replace_spline`: the function
    /// gives `true` for data that `is_spline` accepts.
    ///
    /// # Panics
    ///
    /// For data with no bit of a full spline (a part of the fields, task B.3), for `CP_FREEDOMS` and the
    /// interpolation bits, and for data that `is_spline` rejects: the second mask of the original is not measured
    /// (task B.3).
    fn check_spline_update_data(&self, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let interp = INTERP_N | INTERP_G_NODES | INTERP_V_NODES | INTERP_VECTORS | INTERP_PARAMETERS | INTERP_TYPES;
        assert!(
            data.mask & FULL == FULL && data.mask & (CP_G_NODES | CP_VECTORS) != 0,
            "check_spline_update_data (0x996600) of a part of the fields (the mask {:#x}) comes with task B.3",
            data.mask
        );
        assert!(
            data.mask & (CP_FREEDOMS | interp) == 0,
            "check_spline_update_data (0x996600) with CP_FREEDOMS or interpolation conditions comes with task B.3"
        );
        let mut is_bad = 0;
        let accepted = self.is_spline(data, &mut is_bad);
        assert!(
            accepted,
            "check_spline_update_data (0x996600) of bad data (is_spline gives {is_bad:#x}) comes with task B.3"
        );
        let _ = bad;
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
    #[should_panic(expected = "check_spline_update_data (0x996600) of a part of the fields (the mask 0x341)")]
    fn a_part_of_the_fields_stops() {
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
