//! The interpolation form of a spline (`DCM_BS_DEPENDENCE_INTERP`): the interpolation conditions (`DCM2_ic_node`), the
//! partition merge and the checks of `DCM_add_spline_g`, and the steps of `update_spline` (0x99c9f0) that make the
//! knots and the first control points from the conditions (notes section 123).
//!
//! `gdb` measured the add of the COMSOL `InterpolationCurve` of `x2_comsol_spline` (step 26, and the adds of the
//! splines 24 and 30). The add makes one g node (the spline: the g counter of the manager +36 goes from 7 to 8, the v
//! counter +40 stays 2) and four `DCM2_ic_node` objects, which are not g nodes or v nodes. The constructor
//! (0x61fe70) makes them with the indices 3, 2, 1, and 0, and the list +344 holds them in the sequence 0 thru 3. The
//! add makes no `DCM2_interp_var_g_node` (0x65e170), no `DCM2_interp_d_node` (0x625af0), and no internal condition
//! (0x99fbe0). The mask is 0x17e06f: the types are `G_COI` (1), the durations `ALWAYS` (1), the weights 1.0, and the
//! v nodes are null.
//!
//! `solve_interp_conditions` (0x990e80) gives the conditions to the spline solver ([`super::spline_solver`]) after
//! the first control points, and `update_spline_geometry` (0x5dbd20) makes the curve with the solved control points.

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::spline::SplineInput;
use super::spline::bits::*;
use super::spline_solver::{self, SolveInput, SolverCondition};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::help_parameter::ParametricLimits;
use crate::system::prepare::{maxsd, minsd};

/// `DCM_BS_ITYPE_COI`
pub(crate) const COI: i32 = 0;
/// `DCM_BS_ITYPE_G_COI`
pub(crate) const G_COI: i32 = 1;
/// `DCM_BS_IDURATION_ALWAYS`
const ALWAYS: i32 = 1;

/// `DCM2_idim_sys_manager::splines_450` (manager globals byte +249). Only the backdoor call `DCM2_set_splines_450`
/// (0x2ae680) sets it, and the port has no such call. `gdb` measured 0 in `x2_comsol_spline`.
pub(crate) const SPLINES_450: bool = false;

/// The "reparameterisation allowed" byte of the manager globals (+250). The constructor (0x5a6ba0) writes 1 (the
/// qword +248 gets 0x1000100010001), and only the backdoor call `DCM2_set_reparameterisation_allowed` (0x2ae830)
/// changes it. The port has no such call. `gdb` measured 1 in `x2_comsol_spline` and in the CAD model of the seed
/// 14025.
pub(crate) const REPARAMETERISATION_ALLOWED: bool = true;

/// `DCM_BS_PARAMETERISATION_CHORD_LENGTH`
const CHORD_LENGTH: i32 = 2;
/// `DCM_BS_PARAMETERISATION_CENTRIPETAL`
const CENTRIPETAL: i32 = 3;

/// One interpolation condition: the fields of a `DCM2_ic_node` (0xe8 bytes, vtable 0xDE2DA8) that the port reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct InterpCondition {
    /// The index of the condition in the data (+56)
    pub index: i32,
    /// The `DCM_bs_itype` (+64)
    pub kind: i32,
    /// The parameter on the spline (+72)
    pub parameter: f64,
    /// The parameter of the copy +96 (`orig_parameter`, 0x61fff0): the constructor (0x61fe70) and `set_data`
    /// (0x622710) copy the parameter and the vector of the data into a new 24-byte object. Thus it is the parameter of
    /// the add (`update_interpolation_conditions`, 0x98e670). `set_parameter_from_chord_length` (0x6227e0) writes
    /// only +72
    pub original_parameter: f64,
    /// The vector (+80): the data vector, or the position of the g node after `save_vector` (0x6228b0)
    pub vector: [f64; 2],
    /// The g node of a `G_COI` condition (+104)
    pub g_node: Option<Id<GNode>>,
    /// The weight (+128)
    pub weight: f64,
    /// The `DCM_bs_iduration` (+136)
    pub duration: i32,
    /// The `DCM_bs_istatus` (+200): the constructor (0x61fe70) writes 0, and `solve_interp_conditions` (0x990e80)
    /// writes the status of the solve
    pub status: i32,
    /// The first bond (on the spline) of the DEPENDENCE of the condition (+152): `depg` (the g node of its other bond)
    /// and `compute_vector` read it. The add writes null, `process_interp_dependent` (0x627ab0) writes the bond, and
    /// `DCM2_ic_node::clean_up` (0x622410) writes null again
    pub dependence: Option<Id<super::nodes::Bond>>,
    /// The first bond (on the spline) of the COINCIDENT of a `G_COI` condition (+176): `process_interp_dependent`
    /// writes it, and `clean_up` writes null
    pub coincidence: Option<Id<super::nodes::Bond>>,
    /// The t node of the condition (+184, a `DCM2_ic_t_node`): `process_t_interp_g_coi` (0x620fa0) writes it, and
    /// `clean_up` writes null
    pub t_node: Option<Id<GNode>>,
    /// The two dwords +204 and +208: [`Self::initialise`] copies +212 into them in the PGM solve iteration 1. The
    /// constructor writes 0
    pub previous_statuses: [i32; 2],
    /// The dword +212: [`Self::initialise`] writes 0. The constructor writes 0
    pub solve_status: i32,
    /// The byte +216: [`Self::initialise`] sets it if the last command of the partition (+2800) is 9. The constructor
    /// writes 0
    pub last_command_9: bool,
    /// The vector of the copy +96 (its +8): `set_data` (0x622710) copies the vector of the data. Only
    /// [`Self::restore_data_to_previous`] reads it
    pub original_vector: [f64; 2],
}

impl InterpCondition {
    /// The data of a new condition in `update_interpolation_conditions` (0x98e670): `DCM2_interp_data(kind, 0.0, (0,
    /// 0), null, null, null, 1.0, ALWAYS)` (0x625b40).
    pub(crate) const fn new(index: i32, kind: i32) -> Self {
        Self {
            index,
            kind,
            parameter: 0.0,
            original_parameter: 0.0,
            vector: [0.0, 0.0],
            g_node: None,
            weight: 1.0,
            duration: ALWAYS,
            status: 0,
            dependence: None,
            coincidence: None,
            t_node: None,
            previous_statuses: [0, 0],
            solve_status: 0,
            last_command_9: false,
            original_vector: [0.0, 0.0],
        }
    }

    /// `DCM2_ic_node::restore_data_to_previous()` (0x622880): with a duration of 3 or less (an unsigned compare) and a
    /// copy +96, the parameter gets the parameter of the copy, and a `COI` condition also gets the vector of the copy.
    /// Each condition of the port has the copy of `set_data`. O(1).
    pub fn restore_data_to_previous(&mut self) {
        // A negative duration is a large unsigned value.
        if u32::try_from(self.duration).is_ok_and(|d| d <= 3) {
            self.parameter = self.original_parameter;
            if self.kind == COI {
                self.vector = self.original_vector;
            }
        }
    }

    /// `DCM2_ic_node::initialise()` (0x620d60), with the PGM solve iteration (manager +2224) and the last command of
    /// the partition (+2800). O(1).
    ///
    /// With the iteration 1, +204 and +208 get the dword +212 (`pshufd` 0xE0). Then +212 gets 0, and the last command
    /// 9 sets the byte +216. The original does not clear the byte.
    pub fn initialise(&mut self, iteration: i32, last_command: i32) {
        if iteration == 1 {
            self.previous_statuses = [self.solve_status; 2];
        }
        self.solve_status = 0;
        if last_command == 9 {
            self.last_command_9 = true;
        }
    }
}

/// `DCM2_n_dof(type)` (0x2cbee0): the number of freedoms of a condition, from the table `CSWTCH.256` (0xb896d0): 2
/// for `COI`, `G_COI`, `DERIV1`, and `DERIV2`, 1 for `CURVATURE`, `DERIV1_DIR`, and `DERIV1_LEN`, else 0. O(1).
#[must_use]
pub const fn n_dof(kind: i32) -> i32 {
    match kind {
        0..=3 => 2,
        4..=6 => 1,
        _ => 0,
    }
}

impl<F: Application> System<F> {
    /// The merge of the partitions of the interpolation nodes in `DCM2_idim_sys_manager::add_spline_g` (0x68c7b0, the
    /// decompiled lines 307 thru 545). O(n) in the conditions.
    ///
    /// With `INTERP_G_NODES`, each g node that is not null merges its partition into `target`, in the sequence of the
    /// array. If the mask has `INTERP_TYPES` and the types are not null, only the `G_COI` conditions merge. The v nodes
    /// of the measured scenarios are null, and null v nodes change nothing.
    ///
    /// # Panics
    ///
    /// For a v node that is not null (the flag walk of the v nodes, task B.3).
    pub(crate) fn merge_interp_partitions(&mut self, data: &SplineInput<'_>, target: &mut Option<Id<Partition>>) {
        let m = data.mask;
        if m & INTERP_G_NODES != 0 && data.given & INTERP_G_NODES != 0 {
            let typed = m & INTERP_TYPES != 0 && data.given & INTERP_TYPES != 0;
            for (i, g) in data.interp.g_nodes.iter().enumerate() {
                let Some(g) = *g else { continue };
                if typed && data.interp.types[i] != G_COI {
                    continue;
                }
                let p = self.partition_of(g);
                *target = Some(target.map_or(p, |t| self.merge(t, p)));
            }
        }
        assert!(
            m & INTERP_V_NODES == 0 || !data.interp.v_nodes.contains(&true),
            "the interpolation v nodes of DCM_add_spline_g (0x68c7b0) come with task B.3"
        );
    }

    /// The interpolation form of `is_spline(data, splines_450, tol)` (0x99a040, the decompiled lines 216 thru 636): a
    /// mask with no `CP_N` and with `INTERP_N`, after the tests of the pointers, `RIGIDITY`, `PERIODICITY`, and
    /// `DEGREE`. Each bad field writes its bit into `bad`. O(n) in the conditions.
    ///
    /// The tests: the control point arrays, or else the interpolation g nodes or vectors; the null pointers of the
    /// interpolation arrays; the parameterisation; the parameters (or the parameterisation `CHORD_LENGTH` or
    /// `CENTRIPETAL`); the types (a `G_COI` needs the g nodes, a `COI` the vectors). A parameterisation of 2 thru 4
    /// needs the dependence `INTERP` and the types. Then the groups of equal parameters, [`Self::check_data`] of the
    /// interpolation form, and the scale direction of a scalable spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::rule_conditions_ok`] and [`Self::check_data`].
    pub(crate) fn is_interp_spline(&self, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let m = data.mask;
        let nodes_or_vectors = m & (INTERP_G_NODES | INTERP_VECTORS);
        if m & (CP_G_NODES | CP_VECTORS) != 0 {
            if m & CP_G_NODES != 0 && data.given & CP_G_NODES == 0 {
                *bad |= CP_G_NODES;
                return false;
            }
            if (m & CP_G_NODES == 0 || m & CP_VECTORS != 0) && data.given & CP_VECTORS == 0 {
                *bad |= CP_VECTORS;
                return false;
            }
        } else if nodes_or_vectors == 0 {
            *bad |= INTERP_G_NODES | INTERP_VECTORS;
            return false;
        }
        for bit in [INTERP_G_NODES, INTERP_V_NODES, INTERP_VECTORS] {
            if data.missing(bit) {
                *bad |= bit;
                return false;
            }
        }
        if m & PARAMETERISATION != 0 && data.parameterisation as u32 > 4 {
            *bad |= PARAMETERISATION;
            return false;
        }
        let parameters = m & INTERP_PARAMETERS != 0;
        let by_rule = m & PARAMETERISATION != 0 && matches!(data.parameterisation, 2 | 3);
        let typed = m & INTERP_TYPES != 0;
        if nodes_or_vectors == 0 {
            if parameters {
                *bad |= INTERP_PARAMETERS | INTERP_N;
                return false;
            }
        } else {
            if (!parameters || data.given & INTERP_PARAMETERS == 0) && !by_rule {
                *bad |= INTERP_PARAMETERS | INTERP_N;
                return false;
            }
            for &kind in data.interp.types.iter().take_while(|_| typed) {
                if kind == G_COI && m & INTERP_G_NODES == 0 {
                    *bad |= INTERP_G_NODES;
                    return false;
                }
                if m & INTERP_VECTORS == 0 && kind == COI {
                    *bad |= INTERP_VECTORS;
                    return false;
                }
            }
        }
        let groups = if m & PARAMETERISATION != 0 && matches!(data.parameterisation, 2..=4) {
            if nodes_or_vectors == 0 {
                // The original writes the second mask here, with no OR.
                *bad = INTERP_G_NODES | INTERP_VECTORS | PARAMETERISATION;
                return false;
            }
            if m & INTERP_N == 0 {
                *bad = INTERP_N | PARAMETERISATION;
                return false;
            }
            if m & DEPENDENCE == 0 || data.dependence != 1 {
                *bad = DEPENDENCE | PARAMETERISATION;
                return false;
            }
            if !typed {
                *bad = INTERP_TYPES | PARAMETERISATION;
                return false;
            }
            if !self.rule_conditions_ok(data, parameters, bad) {
                return false;
            }
            !SPLINES_450
        } else {
            nodes_or_vectors != 0 && !SPLINES_450 && typed
        };
        if groups && parameters && !self.interp_groups_ok(data, bad) {
            return false;
        }
        // `check_data(true, periodic, degree, 0, interp_n, data, tol, null)`: the node data of the add is null.
        let check = super::spline::CheckData {
            interp: true,
            periodic: data.periodicity == 1,
            degree: data.degree,
            cp_n: 0,
            interp_n: data.interp_n,
            node: None,
        };
        if !self.check_data(&check, data, bad) {
            return false;
        }
        if m & SCALE_DIRECTION == 0 && matches!(data.rigidity, 2 | 4) {
            *bad |= SCALE_DIRECTION;
            return false;
        }
        true
    }

    /// The conditions of a parameterisation rule (2 thru 4) in `is_spline` (0x99a040, the decompiled lines 403 thru
    /// 603). O(n) in the conditions.
    ///
    /// The conditions divide into the points (the types 0 and 1, an unsigned compare) and the derivatives (the other
    /// types), each in the sequence of the data, with their parameters if the mask has `INTERP_PARAMETERS`.
    ///
    /// - With no `INTERP_PARAMETERS` in the mask: the rule 4 (no reparameterisation) or a derivative condition writes
    ///   `INTERP_PARAMETERS | PARAMETERISATION` (with no OR) and gives `false`.
    /// - With `INTERP_PARAMETERS` and a derivative condition: if the first derivative comes before the first point and
    ///   its parameter is less than the parameter of the first point by more than (|t| + 1) tol, the result is
    ///   `false` with `INTERP_TYPES | PARAMETERISATION` (with no OR). The same occurs if the spline is not periodic
    ///   (the periodicity field is 0), the last derivative comes after the last point, and its parameter is more than
    ///   the parameter of the last point by more than (|t| + 1) tol. The compares are `comisd` with `ja`, thus a NaN
    ///   gives `true`, and the tolerance is the argument `tol` of `is_spline` (the manager globals +104).
    ///
    /// # Panics
    ///
    /// For derivative conditions with no point condition (the original reads the first point of an empty vector), and
    /// for `INTERP_PARAMETERS` in the mask with no parameter array (the original reads a null pointer): task B.3.
    fn rule_conditions_ok(&self, data: &SplineInput<'_>, parameters: bool, bad: &mut u32) -> bool {
        let tol = self.globals.resolutions.relative;
        let n = usize::try_from(data.interp_n).unwrap_or(0);
        let types = data.interp.types;
        let params = data.interp.parameters;
        assert!(
            !parameters || params.len() >= n,
            "is_spline (0x99a040) of a parameterisation rule with INTERP_PARAMETERS and no parameter array reads a null \
             pointer (task B.3)"
        );
        // The derivative conditions (index and parameter), and the point conditions.
        let mut derivatives: Vec<(usize, f64)> = Vec::new();
        let mut points: Vec<(usize, f64)> = Vec::new();
        for (i, &kind) in types.iter().enumerate().take(n) {
            let t = if parameters { params[i] } else { 0.0 };
            // The unsigned compare: a negative type is a derivative condition.
            if u32::try_from(kind).is_ok_and(|k| k <= 1) {
                points.push((i, t));
            } else {
                derivatives.push((i, t));
            }
        }
        if !parameters {
            if data.parameterisation == 4 || !derivatives.is_empty() {
                *bad = INTERP_PARAMETERS | PARAMETERISATION;
                return false;
            }
            return true;
        }
        let (Some(&first_d), Some(&last_d)) = (derivatives.first(), derivatives.last()) else {
            return true;
        };
        let (Some(&first_p), Some(&last_p)) = (points.first(), points.last()) else {
            panic!(
                "is_spline (0x99a040) of a parameterisation rule with derivative conditions and no point condition reads \
                 an empty vector (task B.3)"
            )
        };
        let margin = |t: f64| (t.abs() + 1.0) * tol;
        if first_d.0 < first_p.0 && first_p.1 - first_d.1 > margin(first_d.1) {
            *bad = INTERP_TYPES | PARAMETERISATION;
            return false;
        }
        if data.periodicity != 0 || last_d.0 <= last_p.0 || last_d.1 - last_p.1 <= margin(last_d.1) {
            return true;
        }
        *bad = INTERP_TYPES | PARAMETERISATION;
        false
    }

    /// The groups of equal parameters in `is_spline` (0x99a040, the decompiled lines 504 thru 580). A group holds the
    /// next conditions with a parameter in t ± `maxsd(tol, |t| tol)`, with the parameter t of the first condition of
    /// the group and the tolerance of the manager globals +104. O(n) in the conditions.
    ///
    /// - A parameter less than the group gives `INTERP_PARAMETERS`, and so do two `COI` conditions at one parameter.
    /// - A `CURVATURE` (4) condition gives `INTERP_TYPES`: at once if it is the last condition, else at the end of its
    ///   group.
    /// - At the end of a group, a number of `DERIV1_DIR` (5) conditions that is not the number of `DERIV1_LEN` (6)
    ///   conditions gives `INTERP_TYPES`.
    fn interp_groups_ok(&self, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let tol = self.globals.resolutions.relative;
        // The loop ends at interp_n (`v48`): a periodic spline has one more parameter, which the groups do not read.
        let n = usize::try_from(data.interp_n).unwrap_or(0);
        let params = &data.interp.parameters[..n];
        let mut coi: Option<f64> = None;
        let mut i = 0;
        while i < params.len() {
            let t = params[i];
            let band = maxsd(tol, t.abs() * tol);
            let (mut curvatures, mut directions, mut lengths) = (0, 0, 0);
            let mut j = i;
            while j < params.len() {
                let u = params[j];
                if u > band + t {
                    break;
                }
                if t - band > u {
                    *bad |= INTERP_PARAMETERS;
                    return false;
                }
                match data.interp.types[j] {
                    COI => {
                        if coi.is_some_and(|c| band > (c - t).abs()) {
                            *bad |= INTERP_PARAMETERS;
                            return false;
                        }
                        coi = Some(t);
                    }
                    4 => {
                        curvatures += 1;
                        if j + 1 >= params.len() {
                            *bad |= INTERP_TYPES;
                            return false;
                        }
                    }
                    5 => directions += 1,
                    6 => lengths += 1,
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

    /// `DCM2_spline_g_node_data::update_spline(data, a2)` (0x99c9f0) of the interpolation form for a new node data
    /// (the constructor 0x99f730). O(n²) in the conditions.
    ///
    /// 1. The rigidity (with the scalability), the dependence, the solving mode, and the parameterisation.
    /// 2. With the dependence `INTERP`, the parameterisation `CHORD_LENGTH`, and the types: the new parameters
    ///    ([`chord_length_parameters`], `calculate_new_parameterisation`, 0x9a5a50).
    /// 3. `update_interpolation_conditions` (0x98e670): the conditions of the data.
    /// 4. The links of each condition g node (slot 154): the point gets the spline, then the spline gets the point.
    /// 5. The knots ([`interpolating_knots`], or [`periodic_interpolating_knots`] with the period end of a periodic
    ///    spline: the parameter `interp_n` of the data), and n − order control point infos.
    /// 6. Slot 45 (`update_cache(0, 1, 1, 0)`, which calls `point_point`) of each condition g node that is not a system
    ///    node, in the sequence of the indices (`ic_node(j)`, 0x9897b0, reads the array +352).
    /// 7. `save_interp_vectors(true)` (0x98e450): each condition with a g node keeps the cached position (slot 50).
    /// 8. The first control points ([`initial_control_points`]), and the mask of the data goes into the node data.
    /// 9. [`Self::solve_interp_conditions`] with the weights 1.0, and `update_spline_geometry` (0x5dbd20) with the
    ///    solved control points and the reload of "previous" and "inter".
    ///
    /// # Panics
    ///
    /// For a result of the solve that is not `SOLVED` (the status of the constructor), and for the branches that the
    /// measured add does not reach (task B.3): a rational spline, `CP_FREEDOMS`, `CP_WEIGHTS`, no
    /// parameters, the parameterisation `CENTRIPETAL`, and a dependence that is not `INTERP`.
    ///
    /// The results of the solver, measured with `gdb` in `x2_comsol_spline`. The solve makes four
    /// `DCM2_spline_coi_row` objects (0x2cd080, the row indices 0, 2, 4, and 6), one `DCM2_matrix_non_cyclic_banded(7,
    /// 7, 8)` (0x2b4960), and calls `write_derivative` (0x2cc7f0) four times and the banded `solve` (0x2b3df0) two
    /// times. The result is 0. Then `update_spline_geometry` (0x5dbd20) gets the knots 0, 0, 0, 0, 1, 1, 1, 1, the
    /// weights 1.0, and the control points that follow. The first and the last control points are the first and the
    /// last points of the conditions.
    ///
    /// - The spline 10: (0x3fdf1ce063d954be, 0x3ffa3aa5a311c8a4) and (0x3ffe1be5856a92ad, 0xbfe30c84951e4f41)
    /// - The spline 30: (0x3fe1aa0ac689631e, 0x3ff8fb692a1fed45) and (0x3ffd91610321b4d7, 0xbfe1f6d2543fda88).
    pub(crate) fn write_interp_spline_data(&mut self, g: Id<GNode>, data: &SplineInput<'_>) {
        let m = data.mask;
        let mut spline = self.spline(g).clone();
        if m & RIGIDITY != 0 {
            spline.rigidity = data.rigidity;
            spline.scalability = match data.rigidity {
                1 => 1,
                2 => 2,
                4 => 3,
                0 | 3 => 0,
                _ => spline.scalability,
            };
        }
        // `v138`: slot 70 of the spline is not 1 (the spline is periodic), or the periodicity of the data.
        let periodic = if m & PERIODICITY != 0 {
            data.periodicity == 1
        } else {
            spline.periodic
        };
        assert!(
            m & RATIONALITY == 0 || data.rationality != 1,
            "update_spline (0x99c9f0) of a rational interpolating spline comes with task B.3"
        );
        assert!(
            m & (CP_FREEDOMS | CP_WEIGHTS) == 0,
            "update_spline (0x99c9f0) of an interpolating spline with CP_FREEDOMS or CP_WEIGHTS comes with task B.3"
        );
        if m & DEPENDENCE != 0 {
            spline.dependence = data.dependence;
        }
        if m & SOLVING_MODE != 0 {
            spline.solving_mode = data.solving_mode;
        }
        if m & PARAMETERISATION != 0 {
            spline.parameterisation = data.parameterisation;
        }
        assert!(
            m & INTERP_PARAMETERS != 0,
            "update_spline (0x99c9f0) of an interpolating spline with no parameters comes with task B.3"
        );
        let order = usize::try_from(data.degree).expect("is_spline gives a positive degree") + 1;
        let tol = self.globals.resolutions.relative;
        let mut params = Vec::new();
        if m & DEPENDENCE != 0 && spline.dependence == 1 && matches!(spline.parameterisation, 2 | 3) {
            let typed = m & INTERP_TYPES != 0;
            let gate = typed && (m & INTERP_VECTORS != 0 || m & INTERP_G_NODES != 0);
            if gate {
                assert!(
                    spline.parameterisation == 2,
                    "calculate_new_parameterisation<DCM2_Centripetal_vec2> (0x9a7b50) comes with task B.3"
                );
                let accuracy = SPLINE_CONSTRUCTOR_LIMITS.accuracy(tol);
                let (ok, values) = self.chord_length_parameterisation(data, accuracy, periodic);
                assert!(
                    m & INTERP_G_NODES != 0 || ok,
                    "the BAD_DATA of a failed parameterisation in update_spline (0x99c9f0) comes with task B.3"
                );
                if periodic && ok {
                    spline.period = values[values.len() - 1];
                }
                params = values;
            }
        }
        assert!(
            spline.dependence == 1,
            "the control points of an interpolating spline with the dependence CP (0x99c9f0) come with task B.3"
        );
        spline.conditions = interp_conditions(data, &params);
        if periodic {
            // `update_interpolation_conditions` (0x98e670): the parameter `interp_n` of the data is the period end.
            spline.period = data.interp.parameters[spline.conditions.len()];
        }
        // Each `DCM2_ic_node` is a `DCM2_io_handled`: its constructor (0x61fe70) takes the next handle (+52).
        for _ in &spline.conditions {
            self.skip_handle();
        }
        let knots = if periodic {
            periodic_interpolating_knots(&spline.conditions, order, spline.period, tol)
        } else {
            interpolating_knots(&spline.conditions, order, tol)
        };
        let n = knots.len() - order;
        spline.control_nodes.resize(n, None);
        spline.control_bonds.resize(n, None);
        // The list of a new node data holds the conditions in the sequence of their indices. Thus the links (in the
        // sequence of the list) and the refresh (in the sequence of the indices) have one sequence.
        let nodes: Vec<Id<GNode>> = spline.conditions.iter().filter_map(|c| c.g_node).collect();
        self.geometry_mut(g).spline = Some(Box::new(spline));
        for &ic in &nodes {
            self.add_application_g_node(ic, g);
            self.add_application_g_node(g, ic);
        }
        for &ic in &nodes {
            if !self.system_node(ic) {
                self.update_g_cache(ic, true, 0);
            }
        }
        let positions: Vec<Option<[f64; 2]>> = self
            .spline(g)
            .conditions
            .iter()
            .map(|c| c.g_node.map(|ic| self.control_point_position(ic)))
            .collect();
        let spline = self.spline_mut(g);
        for (condition, position) in spline.conditions.iter_mut().zip(positions) {
            if let Some(position) = position {
                condition.vector = position;
            }
        }
        let period = periodic.then_some(spline.period);
        let mut points = initial_control_points(&spline.conditions, &knots, order, n, tol, period);
        spline.mask |= m;
        let weights = vec![1.0; n];
        let result = self.solve_interp_conditions(g, periodic, order, &knots, &weights, &mut points, false, false);
        assert!(
            result == spline_solver::SOLVED,
            "the result {result} of solve_interp_conditions (0x990e80) in update_spline (0x99c9f0) comes with task B.3"
        );
        self.spline_mut(g)
            .update_spline_geometry(periodic, order - 1, knots, &points, &weights, true);
    }

    /// `DCM2_spline_g_node_data::solve_interp_conditions(periodic, order, n, m, knots, weights, points, compute,
    /// linear)` (0x990e80). Return the result of the solve. O(s m n²) for s Newton steps, m conditions, and n control
    /// points. The flag `periodic` goes to the classes and to the solver.
    ///
    /// 1. No condition gives [`spline_solver::SOLVED`].
    /// 2. The data of the solver for each condition, in the sequence of the indices (`ic_node(j)`, 0x9897b0): the
    ///    type, the parameter, the weight, and [`Self::interp_vector`] (`compute` = `compute_vector`, 0x620080, which
    ///    gives the same vector with no interpolation variable). The count and the conditions of a split child come
    ///    from the original ([`Self::split_original`]): `n_interp_conditions` (0x988d30) and `ic_node` go through the
    ///    split child data (0x9af220, 0x9af270). `gdb` measured the CAD seed 11658: `regenerate_during_compute` of the
    ///    split child of a frozen spline writes the solved control points of the moved points into the original.
    /// 3. `control_point_freedom` (0x990d90) is `FREE` for each control point of a spline with the dependence `INTERP`.
    ///    The classes come from [`equivalence_classes`], and [`remove_interpolation_conditions`] gives the balance of
    ///    the freedoms and the status 0 of each condition.
    /// 4. `an_interp_dependent_spline` is true: no condition is skipped. Then [`spline_solver::solve`], and its scale
    ///    goes into the manager globals +296.
    /// 5. With `compute` = `false`, each condition gets the status: 2 for `OVER_DEFINED`, 3 for `NOT_SOLVED`, else the
    ///    status of the remove (0). The original writes the statuses in the sequence of the list.
    ///
    /// # Panics
    ///
    /// For the branches that the measured scenarios do not reach (task B.3): the dependence `CP`, a negative balance of
    /// the freedoms (the removal of the conditions), and the types `DERIV1_DIR` and `DERIV1_LEN`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn solve_interp_conditions(
        &mut self,
        g: Id<GNode>,
        periodic: bool,
        order: usize,
        knots: &[f64],
        weights: &[f64],
        points: &mut [[f64; 2]],
        compute: bool,
        linear: bool,
    ) -> u32 {
        // `n_interp_conditions` (0x988d30) and `ic_node` (0x988d60) of a split child go through its split child data
        // (0x9af220, 0x9af270) to the node data of the original (slot 62 of the parent).
        let owner = self.split_original(g);
        let spline = self.spline(owner);
        let m = spline.conditions.len();
        if m == 0 {
            return spline_solver::SOLVED;
        }
        assert!(
            spline.dependence == 1,
            "solve_interp_conditions (0x990e80) of a spline with the dependence CP comes with task B.3"
        );
        let conditions: Vec<SolverCondition> = (0..m)
            .map(|j| {
                let c = spline
                    .conditions
                    .iter()
                    .find(|c| usize::try_from(c.index) == Ok(j))
                    .expect("ic_node(j) gives the condition with the index j");
                assert!(
                    !matches!(c.kind, 5 | 6),
                    "the DERIV1_DIR and DERIV1_LEN conditions of solve_interp_conditions (0x990e80) come with task B.3"
                );
                SolverCondition {
                    kind: c.kind,
                    parameter: c.parameter,
                    vector: self.interp_vector(c, compute),
                    weight: c.weight,
                    skip: false,
                }
            })
            .collect();
        let freedoms = vec![0; points.len()];
        // `assign_equivalence_classes` reads the mask (+32) and the control nodes (+80) of the node data of `g`
        // itself.
        let own = self.spline(g);
        let args = ClassArgs {
            mask: own.mask,
            order,
            periodic,
            linear_resolution: self.globals.resolutions.linear,
        };
        let classes = equivalence_classes(&args, &own.control_nodes, points, |c| self.split_original(c));
        let balance = remove_interpolation_conditions(&freedoms, &classes, &conditions);
        assert!(
            balance >= 0,
            "the removal of the interpolation conditions (0x2cbf00) with the balance {balance} comes with task B.3"
        );
        let input = SolveInput {
            periodic,
            order,
            linear,
            knots,
            weights,
            freedoms: &freedoms,
            classes: &classes,
            conditions: &conditions,
            linear_resolution: self.globals.resolutions.linear,
            relative_resolution: self.globals.resolutions.relative,
        };
        let outcome = spline_solver::solve(&input, points);
        if let Some(scale) = outcome.scale {
            self.globals.spline_scale = scale;
        }
        if !compute {
            let status = match outcome.result {
                spline_solver::OVER_DEFINED => 2,
                spline_solver::NOT_SOLVED => 3,
                _ => 0,
            };
            for c in &mut self.spline_mut(g).conditions {
                c.status = status;
            }
        }
        outcome.result
    }

    /// The solve of the interpolation conditions in the shape change of the spline `g`: the decompiled lines 302 thru
    /// 443 of `apply_shape_change` (0x99b250) and 257 thru 406 of `apply_external_shape_change` (0x99be20). Return the
    /// result of the solve and the solved control points. O(s m n²), refer to [`Self::solve_interp_conditions`].
    ///
    /// 1. The order is slot 140 of the spline with `false` (the degree of the curve + 1), and n is the number of
    ///    control points (node data +328).
    /// 2. The knots are slot 144 (`spline_knot(i, false)`, 0x5db000) for i < order + n, the weights slot 143
    ///    (`spline_weight(i, false)`, 0x5dafc0), and the first points slot 142 ([`Self::spline_control_point`]).
    /// 3. [`Self::solve_interp_conditions`] with `periodic` = slot 70 is not 1 (the periodic flag of the curve),
    ///    `compute` = `true`, and `linear`.
    ///
    /// `gdb` measured `x2_comsol_spline` (the state 5, then the state 4 of `apply_shape_change`, then the state 4 of
    /// `apply_external_shape_change`): the knots 0, 0, 0, 0, 1, 1, 1, 1, the weights 1.0, and the result 0. The first
    /// point of the state 5 is (0x3fb9c31b7aea9b47, 0xbfb95a3b298c4f6d): the control point (0.1, −0.1) of the curve with
    /// the jiggled transform of the spline.
    pub(crate) fn solve_interp_shape(&mut self, g: Id<GNode>, linear: bool) -> (u32, Vec<[f64; 2]>) {
        let spline = self.spline(g);
        let order = spline.curve.degree + 1;
        let n = spline.control_nodes.len();
        let knots = spline.curve.knots[..order + n].to_vec();
        let weights: Vec<f64> = spline.curve.points[..n].iter().map(|p| p[2]).collect();
        let periodic = spline.periodic;
        let mut points: Vec<[f64; 2]> = (0..n).map(|i| self.spline_control_point(g, i)).collect();
        let result = self.solve_interp_conditions(g, periodic, order, &knots, &weights, &mut points, true, linear);
        (result, points)
    }

    /// `DCM2_spline::spline_control_point(i, false, true)` (slot 142, 0x5db040) of the spline `g`: the control point
    /// (w x, w y) / w of the "app-spl" (+520) if w > 0 (`divpd`), else (0, 0). In an apply-transforms state that is not
    /// 0, `DCM2_geometry::apply_transform_to` (0x5b6f50) applies the transform of the spline
    /// ([`Self::transformed_position`]). O(1).
    pub(crate) fn spline_control_point(&self, g: Id<GNode>, i: usize) -> [f64; 2] {
        let [wx, wy, w] = self.spline(g).curve.points[i];
        let plain = if w > 0.0 {
            d3u::geom::Vec2::new(wx / w, wy / w)
        } else {
            d3u::geom::Vec2::ZERO
        };
        let p = self.transformed_position(g, plain);
        [p.x, p.y]
    }

    /// `DCM2_spline_g_node_data::new_parameterisation()` (0x99b050) of the spline `g`. The result is `true`. O(m²) in
    /// the m conditions (refer to [`interpolating_knots`]).
    ///
    /// 1. Slot 52 (`an_interp_dependent_spline`) is the base function: a dependence that is not `INTERP` (+40)
    ///    returns.
    /// 2. The parameterisation 0 (+48) and a byte +250 of the manager globals of 0 ([`REPARAMETERISATION_ALLOWED`])
    ///    return.
    /// 3. Slot 59 of the node data of the original (slot 62, [`Self::split_original`]) is
    ///    `DCM2_spline_g_node_data::spline_g_node_data` (0x9a3e80), which gives its own node data. Thus the steps that
    ///    follow change the original, also for a split child. The tests of the steps 1, 2, and 4 read the node data of
    ///    `g`. `gdb` measured the CAD model of the seed 6088: slot 59 is 0x9a3e80 in each of the 44 calls.
    /// 4. `CHORD_LENGTH` (2) and the parameterisation 4 (`(p − 2) & ~2` is 0) take
    ///    [`Self::chord_length_new_parameterisation`] of the original. Only the parameterisation 2 is measured.
    ///
    /// `gdb` measured each call of `x2_comsol_spline` and of the CAD model of the seed 14025: the dependence `INTERP`,
    /// the parameterisation 2, and the byte +250 is 1.
    ///
    /// # Panics
    ///
    /// For the parameterisation 4 (not measured), for `CENTRIPETAL`
    /// (`new_parameterisation<DCM2_Centripetal_vec2>`, 0x9a7910), and for the
    /// other parameterisations (the application callout of the decompiled lines 48 thru 82: slot 54 of the frustum with
    /// the mask (+32 & 0x80) | 0x20000): task B.3.
    pub(crate) fn new_parameterisation(&mut self, g: Id<GNode>) -> bool {
        let spline = self.spline(g);
        if spline.dependence != 1 || spline.parameterisation == 0 || !REPARAMETERISATION_ALLOWED {
            return true;
        }
        let parameterisation = spline.parameterisation;
        let original = self.split_original(g);
        match parameterisation {
            CHORD_LENGTH => self.chord_length_new_parameterisation(original),
            4 => panic!(
                "new_parameterisation<DCM2_Chord_length_vec2> (0x9a61b0) for the parameterisation 4 is not measured: \
                 task B.3"
            ),
            CENTRIPETAL => panic!("new_parameterisation<DCM2_Centripetal_vec2> (0x9a7910) comes with task B.3"),
            other => panic!(
                "the application callout of new_parameterisation (0x99b0d8) for the parameterisation {other} comes \
                 with task B.3"
            ),
        }
        true
    }

    /// `DCM2_spline_g_node_data::new_parameterisation<DCM2_Chord_length_vec2>()` (0x9a61b0) of the spline `g`. O(m²) in
    /// the m conditions.
    ///
    /// 1. [`Self::update_chord_length_parameters`]. A result of `false` stops here.
    /// 2. The knot vector of the node data (+408) gets the size order + n, with the order of slot 140 and the n control
    ///    points (+328). `find_interpolating_knot_vector(false, order, knots)` (0x98a7f0, [`interpolating_knots`])
    ///    writes it, and its result is the number of distinct parameters + the order.
    /// 3. If the result is order + n: `DCM2_spline::update_knot_vector` (0x5dbd60) writes the knots 0 thru p + n (the
    ///    degree +664 and the count +912 of the "app-spl") into the curve with `DCM2_spl_2d::update_knot` (0x985fe0).
    ///    The limits (+408 and +416 of the spline) do not change. The curve of each node of the split family of `g`
    ///    gets the knots, because a split child reads the curve of its original (`gdb` measured the CAD seed 13742:
    ///    the solve of a split child reads the new knots of the original).
    ///
    /// The port does not keep the knot vector +408 of the node data: the knots of the curve are the same values.
    ///
    /// `gdb` measured `x2_comsol_spline`: `update_knot_vector` with the degree 3, the count 4, and the knots 0, 0, 0,
    /// 0, 1, 1, 1, 1.
    ///
    /// A periodic spline (slot 70 is not 1) takes [`periodic_interpolating_knots`] with the period end +368.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::update_chord_length_parameters`] and [`interpolating_knots`].
    fn chord_length_new_parameterisation(&mut self, g: Id<GNode>) {
        if !self.update_chord_length_parameters(g) {
            return;
        }
        let tol = self.globals.resolutions.relative;
        let spline = self.spline_mut(g);
        let order = spline.curve.degree + 1;
        let n = spline.control_nodes.len();
        let knots = if spline.periodic {
            periodic_interpolating_knots(&spline.conditions, order, spline.period, tol)
        } else {
            interpolating_knots(&spline.conditions, order, tol)
        };
        if knots.len() != order + n {
            return;
        }
        let count = spline.curve.degree + spline.curve.points.len() + 1;
        spline.curve.knots[..count].copy_from_slice(&knots[..count]);
        self.copy_curve_to_split_family(g);
    }

    /// `DCM2_spline_g_node_data::update_parameters<DCM2_Chord_length_vec2>()` (0x9a5e30) of the spline `g`, with
    /// `load_spline_data<DCM2_Chord_length_vec2>` (0x9a48a0). Return `true` if the conditions have new parameters.
    /// O(m) in the m conditions.
    ///
    /// 1. `load_spline_data`: for each condition `ic_node(i)` (0x9897b0, the index i), its type, the index i if the type
    ///    is `COI` or `G_COI`, the point `compute_vector` ([`Self::interp_vector`]), and the parameter of the add
    ///    (`orig_parameter`, +96). A periodic spline also adds the period (+368).
    /// 2. Each condition before the first `COI` or `G_COI` index must have a parameter in the parametric accuracy
    ///    (slot 187) of the parameter of the add of that index: else the result is `false`.
    /// 3. `calculate_parameters<DCM2_Chord_length_vec2>(types, points, params, indices, periodic, out)` (0x9a4e80,
    ///    [`chord_length_parameters`]) with the parametric accuracy of the spline. Its result `true` writes each new
    ///    parameter with `set_parameter_from_chord_length` (0x6227e0): the parameter +72, and slot 378 of the object
    ///    +184, which the port does not make (`gdb` measured null).
    ///
    /// `gdb` measured `x2_comsol_spline`: the accuracy 0x3ce4000000000000 (the limits 0 and 1), and the state 5 gives
    /// the parameters 0, 0x3fd68275c53424e7, 0x3fe4a17e64e1ebe6, and 1 from the jiggled points. The state 4 gives the
    /// parameters of the add again (0x3fd682a1974b8017 and 0x3fe4a16e8462322b).
    ///
    /// # Panics
    ///
    /// For no `COI` and `G_COI` condition (the original reads an empty vector), for a condition before the first `COI`
    /// or `G_COI` (the types 2 thru 6, which `is_spline` does not let the chord rule have), and for the stops of
    /// [`chord_length_parameters`]: task B.3.
    fn update_chord_length_parameters(&mut self, g: Id<GNode>) -> bool {
        let spline = self.spline(g);
        let m = spline.conditions.len();
        let mut points = Vec::with_capacity(m);
        let mut params = Vec::with_capacity(m);
        let mut indices = Vec::with_capacity(m);
        for i in 0..m {
            let c = self.ic_node(g, i);
            if matches!(c.kind, COI | G_COI) {
                indices.push(i);
            }
            points.push(self.interp_vector(c, true));
            params.push(c.original_parameter);
        }
        // `load_spline_data`: slot 70 of the spline is 0 (periodic), and the period end goes after the parameters.
        let periodic = spline.periodic;
        if periodic {
            params.push(spline.period);
        }
        assert!(
            indices.first() == Some(&0),
            "update_parameters (0x9a5e30) with a condition before the first COI or G_COI comes with task B.3"
        );
        let accuracy = spline.limits.accuracy(self.globals.resolutions.relative);
        let (ok, values) = chord_length_parameters(&points, &params, &indices, accuracy, periodic);
        if !ok {
            return false;
        }
        for (i, value) in values.into_iter().enumerate().take(m) {
            let index = self.ic_index(g, i);
            self.spline_mut(g).conditions[index].parameter = value;
        }
        true
    }

    /// `DCM2_spline_g_node_data::is_an_interpolation_point(point, null)` (slot 60, 0x989cd0) of the spline `g`: `true`
    /// if `point` is a point (the type 0) and `compute_gnode` (0x6203d0) of a condition `ic_node(i)`, from 0, is the
    /// point. `compute_gnode` gives null with no g node (+104), else `depg` with a DEPENDENCE (+152), else the g node.
    /// O(m) in the m conditions.
    ///
    /// # Panics
    ///
    /// For a split spline (`DCM2_split_child_data::ic_node`, task B.3).
    pub(crate) fn is_an_interpolation_point(&self, g: Id<GNode>, point: Id<GNode>) -> bool {
        if self.geometry(point).kind != crate::model::kinds::GeometryKind::POINT {
            return false;
        }
        self.assert_no_split_conditions(g, "is_an_interpolation_point (0x989cd0)");
        (0..self.spline(g).conditions.len()).any(|i| {
            let c = self.ic_node(g, i);
            c.g_node.map(|ic| c.dependence.map_or(ic, |h| self.other_node(h))) == Some(point)
        })
    }

    /// `DCM2_spline_g_node_data::mark_interpolation_points_incremental()` (0x990530) of the spline `g`: if
    /// `external_interpolation_points` (0x9903f0) gives `true` (a condition `ic_node(i)` with a g node that is not a
    /// system node, slot 55), the g node of each condition `ic_node(i)`, from 0, gets [`Self::mark_incremental`]. O(m)
    /// in the m conditions.
    ///
    /// # Panics
    ///
    /// For a split spline (`DCM2_split_child_data::ic_node`, task B.3), and for the stops of
    /// [`Self::mark_incremental`].
    pub(crate) fn mark_interpolation_points_incremental(&mut self, g: Id<GNode>) {
        self.assert_no_split_conditions(g, "mark_interpolation_points_incremental (0x990530)");
        let m = self.spline(g).conditions.len();
        let external = (0..m).any(|i| self.ic_node(g, i).g_node.is_some_and(|ic| !self.system_node(ic)));
        if !external {
            return;
        }
        for i in 0..m {
            if let Some(ic) = self.ic_node(g, i).g_node {
                self.mark_incremental(ic);
            }
        }
    }

    /// Stop at the conditions of a split child: slot 14 (+112) of the g node gives a `DCM2_split_child_data`, and
    /// `n_interp_conditions` and `ic_node` read its parent (task B.3). O(n) in the split nodes.
    ///
    /// # Panics
    ///
    /// For a spline that is a split child.
    fn assert_no_split_conditions(&self, g: Id<GNode>, function: &str) {
        assert!(
            !self.split_nodes.parent.contains_key(&g),
            "DCM2_split_child_data::ic_node in {function} of a split spline comes with task B.3"
        );
    }

    /// `DCM2_spline_g_node_data::ic_node(i)` (0x9897b0) of the spline `g`: the condition with the index i (the array
    /// +352). O(m) in the m conditions.
    ///
    /// # Panics
    ///
    /// For no condition with the index i.
    pub(crate) fn ic_node(&self, g: Id<GNode>, i: usize) -> &InterpCondition {
        &self.spline(g).conditions[self.ic_index(g, i)]
    }

    /// `DCM2_spline_g_node_data::n_interp_conditions()` (slot 54, 0x988d30) and `ic_node(i, false)` (slot 55,
    /// 0x988d60) of the spline `g`: the parameter (+72) of each condition, from the index 0. O(m²) in the m
    /// conditions.
    ///
    /// # Panics
    ///
    /// For a spline that is a split child (`DCM2_split_child_data::ic_node`, task B.3).
    pub(crate) fn ic_parameters(&self, g: Id<GNode>) -> Vec<f64> {
        self.assert_no_split_conditions(g, "n_interp_conditions (0x988d30)");
        (0..self.spline(g).conditions.len())
            .map(|i| self.ic_node(g, i).parameter)
            .collect()
    }

    /// `DCM2_ic_node::set_parameter(t)` (0x6227b0) of the condition with the index i of the spline `g`: +72 becomes
    /// t. Then slot 378 of the ic t node at +184, if any (`DCM2_ic_t_node::update_frozen_value(t)`, 0xb01530,
    /// [`Self::ic_t_update_frozen_value`]). `gdb` measured +184 null in each call of `DCM2_regeneration_cache::restore`
    /// (0x8fbf50) of the generated CAD model of seed 13592. O(m) in the m conditions.
    pub(crate) fn set_ic_parameter(&mut self, g: Id<GNode>, i: usize, t: f64) {
        let k = self.ic_index(g, i);
        self.spline_mut(g).conditions[k].parameter = t;
        if let Some(node) = self.spline(g).conditions[k].t_node {
            self.ic_t_update_frozen_value(node, t);
        }
    }

    /// The position in the list of the condition with the index i of the spline `g`. O(m) in the m conditions.
    ///
    /// # Panics
    ///
    /// For no condition with the index i.
    fn ic_index(&self, g: Id<GNode>, i: usize) -> usize {
        self.spline(g)
            .conditions
            .iter()
            .position(|c| usize::try_from(c.index) == Ok(i))
            .expect("ic_node(i) gives the condition with the index i")
    }

    /// The first loop of `DCM2_idimension_system::underdefined_system_nodes()` (0x636420) in the partition `p`: for
    /// each condition of each spline of the unknown list, `depg` (0x622cc0, the g node of the other bond of the
    /// DEPENDENCE +152) counts 1 if it is a line with no flag of the loop, and gets the flag. A condition with no
    /// DEPENDENCE, or with a `depg` that is not a line, counts nothing. O(s m) for s splines with m conditions.
    ///
    /// `gdb` measured `x2_comsol_spline`: each `depg` of the `InterpolationCurve` is a point, thus the result is 0 and
    /// the second loop sees no flag.
    ///
    /// # Panics
    ///
    /// For a condition with a DEPENDENCE to a line: the count and the flag that the second loop reads come with task
    /// B.3.
    pub(crate) fn underdefined_condition_lines(&self, p: Id<Partition>) -> i32 {
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let Some(spline) = self.geometry(g).spline.as_deref() else {
                continue;
            };
            for h in spline.conditions.iter().filter_map(|c| c.dependence) {
                assert!(
                    self.geometry(self.other_node(h)).kind != crate::model::kinds::GeometryKind::LINE,
                    "a line of the depg (0x622cc0) of a condition in the first loop of underdefined_system_nodes \
                     (0x636420) comes with task B.3"
                );
            }
        }
        0
    }

    /// `DCM2_ic_node::compute_vector()` (0x620080) with `compute`, else `DCM2_ic_node::vector()` (0x620000). O(1).
    ///
    /// - `compute_vector` with a DEPENDENCE (+152): `depg` (0x622cc0, the g node of the other bond) gives the vector.
    ///   For the types `COI` and `G_COI`, it is slot 50 (`value(1)`) of `depg`: the cached position with the
    ///   transform of the apply state, also in the state 0.
    /// - `vector`, and `compute_vector` with no DEPENDENCE and no variable bond (+160): with a g node (+104) and an
    ///   apply-transforms state that is not 0, slot 50 of `depg` if the condition has a DEPENDENCE, else of the g node.
    ///   Else the vector +80.
    ///
    /// The port makes no variable bond (+160): the add stops for an interpolation v node. `gdb` measured
    /// `x2_comsol_spline` and the CAD model of the seed 14025: the four `G_COI` conditions of each spline have a
    /// DEPENDENCE to the point of the condition, and +160 and +168 are null.
    ///
    /// # Panics
    ///
    /// For `compute_vector` with a DEPENDENCE and a type that is not `COI` or `G_COI` (the variable values of the
    /// derivative types, task B.3).
    pub(crate) fn interp_vector(&self, c: &InterpCondition, compute: bool) -> [f64; 2] {
        let depg = c.dependence.map(|h| self.other_node(h));
        let slot_50 = |g: Id<GNode>| {
            let [x, y] = self.control_point_position(g);
            let p = self.transformed_position(g, d3u::geom::Vec2::new(x, y));
            [p.x, p.y]
        };
        if compute && let Some(depg) = depg {
            assert!(
                matches!(c.kind, COI | G_COI),
                "compute_vector (0x620080) of a condition of the type {} with a DEPENDENCE comes with task B.3",
                c.kind
            );
            return slot_50(depg);
        }
        match c.g_node {
            Some(ic) if self.globals.apply_state.0 != 0 => slot_50(depg.unwrap_or(ic)),
            _ => c.vector,
        }
    }

    /// `calculate_new_parameterisation<DCM2_Chord_length_vec2>(data, out)` (0x9a5a50): the types of the data, the point
    /// of each condition (the cached position of a `G_COI` g node, slot 50, or the vector of a `COI`), the parameters of
    /// the data, and the indices of the `COI` and `G_COI` conditions. Then [`chord_length_parameters`] with the
    /// parametric accuracy `accuracy` of the spline (slot 187) and the flag `periodic`. O(n) in the conditions.
    ///
    /// `get_interp_parameters` (0x99af00) gives `interp_n` parameters, one more with the bit `PERIODICITY` and the
    /// periodicity 1, and none with no `INTERP_PARAMETERS`.
    fn chord_length_parameterisation(&self, data: &SplineInput<'_>, accuracy: f64, periodic: bool) -> (bool, Vec<f64>) {
        let n = usize::try_from(data.interp_n).unwrap_or(0);
        let count = if data.mask & INTERP_PARAMETERS == 0 {
            0
        } else {
            n + usize::from(data.mask & PERIODICITY != 0 && data.periodicity == 1)
        };
        let params = &data.interp.parameters[..count];
        let mut points = vec![[0.0, 0.0]; n];
        let mut indices = Vec::with_capacity(n);
        for (i, point) in points.iter_mut().enumerate() {
            match data.interp.types[i] {
                G_COI => {
                    let g = data.interp.g_nodes[i].expect("check_data gives a g node for each G_COI");
                    *point = self.control_point_position(g);
                    indices.push(i);
                }
                COI => {
                    *point = data.interp.vectors[i];
                    indices.push(i);
                }
                _ => {}
            }
        }
        chord_length_parameters(&points, params, &indices, accuracy, periodic)
    }
}

/// The array +360 of `DCM2_spline_g_node_data::order_interpolation_conditions()` (0x98c950): the indices of the
/// conditions (in the sequence of the list) in the sequence of their types `COI` thru `DERIV1_LEN`, and in the
/// sequence of the list for one type. `ic_node(i, true)` (0x988d60) reads this array. O(m) in the m conditions.
///
/// The original counts the types 0 thru 5, and then writes each condition at the next position of its type. A type
/// that is not 0 thru 6 gets no position.
#[must_use]
pub fn interpolation_order(conditions: &[InterpCondition]) -> Vec<usize> {
    (0..=6)
        .flat_map(|kind| {
            conditions
                .iter()
                .enumerate()
                .filter(move |(_, c)| c.kind == kind)
                .map(|(i, _)| i)
        })
        .collect()
}

/// `DCM2_spline_update_rules::interppolation_conditions_update(mask)` (0x9995c0): the bit 0x10000 of the update mask
/// if a condition of the list is not `G_COI`. O(m) in the conditions.
#[must_use]
pub fn interp_conditions_update(conditions: &[InterpCondition]) -> u32 {
    if conditions.iter().any(|c| c.kind != G_COI) {
        0x1_0000
    } else {
        0
    }
}

/// The arguments of [`equivalence_classes`] other than the control points.
#[derive(Clone, Copy, Debug)]
pub struct ClassArgs {
    /// The mask of the node data (+32)
    pub mask: u32,
    /// The order of the spline
    pub order: usize,
    /// The periodic flag
    pub periodic: bool,
    /// The tolerance (the linear resolution, manager globals +88)
    pub linear_resolution: f64,
}

/// `assign_equivalence_classes(mask, n, order, periodic, infos, points, out, tol)` (0x9883d0). O(n²) in the n control
/// points.
///
/// The first c control points get the classes: each control point with no g node gets a new class, and the control
/// points of one g node share its class, in the sequence of the first occurrence. Each control point i ≥ c then gets
/// the class of the control point i − c. c is n, except for a periodic spline:
///
/// - With no `CP_N` in the mask: c = n − order + 1.
/// - With `CP_N` and `CP_G_NODES`: c = n − order + 1, unless two control points i and i + c (i < order − 1) both have
///   g nodes with different originals (slot 62, `original`); then c = n.
/// - With `CP_N` and only `CP_VECTORS`: the first control point j from n − order + 1 with |p_0 − p_j| < the tolerance
///   gives c = j, unless a pair (p_{j + i}, p_i) is at the tolerance or more apart; with no such j, c = n.
/// - With `CP_N` and neither: c = n.
///
/// The original keeps a mark in each control g node (+48) and writes the old value back at the end.
#[must_use]
pub fn equivalence_classes(
    args: &ClassArgs,
    nodes: &[Option<Id<GNode>>],
    points: &[[f64; 2]],
    original: impl Fn(Id<GNode>) -> Id<GNode>,
) -> Vec<usize> {
    let n = nodes.len();
    let wrap = n.saturating_sub(args.order.saturating_sub(1));
    let distance = |a: [f64; 2], b: [f64; 2]| d3u::geom::Vec2::new(a[0] - b[0], a[1] - b[1]).length();
    let count = if !args.periodic {
        n
    } else if args.mask & CP_N == 0 {
        wrap
    } else if args.mask & CP_G_NODES != 0 {
        let differ = (0..args.order.saturating_sub(1)).any(|i| match (nodes[i], nodes[i + wrap]) {
            (Some(a), Some(b)) => original(a) != original(b),
            _ => false,
        });
        if differ { n } else { wrap }
    } else if args.mask & CP_VECTORS != 0 {
        if args.order <= 1 {
            wrap
        } else {
            match (wrap..n).find(|&j| args.linear_resolution > distance(points[0], points[j])) {
                None => n,
                Some(j) => {
                    if (0..n - j).any(|i| distance(points[j + i], points[i]) >= args.linear_resolution) {
                        n
                    } else {
                        j
                    }
                }
            }
        }
    } else {
        n
    };
    let mut classes = Vec::with_capacity(n);
    let mut next = 0;
    for (i, node) in nodes.iter().enumerate().take(count) {
        let earlier = node.and_then(|g| (0..i).find(|&j| nodes[j] == Some(g)));
        classes.push(earlier.map_or_else(
            || {
                next += 1;
                next - 1
            },
            |j| classes[j],
        ));
    }
    for i in count..n {
        classes.push(classes[i - count]);
    }
    classes
}

/// `DCM2_remove_interpolation_conditions(n, freedoms, classes, m, conditions, statuses, tol)` (0x2cbf00) for a
/// balance that is not negative: two freedoms for each class with a control point that is not fixed (the first such
/// control point of the class), less the freedoms of each condition ([`n_dof`]). The original writes the status 0 of
/// each condition. O(n + m).
///
/// # Panics
///
/// For a class index that is not less than n: the original reads after its array.
#[must_use]
pub fn remove_interpolation_conditions(freedoms: &[i32], classes: &[usize], conditions: &[SolverCondition]) -> i32 {
    let mut seen = vec![false; freedoms.len()];
    let mut balance = 0;
    for (&freedom, &class) in freedoms.iter().zip(classes) {
        if !seen[class] && freedom != 1 {
            seen[class] = true;
            balance += 2;
        }
    }
    for c in conditions {
        balance -= n_dof(c.kind);
    }
    balance
}

/// The parametric limits that the constructor of `DCM2_parametric` (0x76d1e0) writes into a new `DCM2_spline` (+408
/// and +416, from 0xba2050): hi = 1 and lo = −1. The constructor writes their accuracy into +440 (slot 187), thus the
/// accuracy of a new spline is 2 tol. `gdb` measured 0x3cf4000000000000 at the add of `x2_comsol_spline`.
const SPLINE_CONSTRUCTOR_LIMITS: ParametricLimits = ParametricLimits {
    limited: true,
    hi: 1.0,
    lo: -1.0,
};

/// The conditions of a new node data: `update_interpolation_conditions(data, periodic, params)` (0x98e670). O(n) in
/// the conditions.
///
/// The original makes `interp_n` conditions with the indices n − 1 down to 0 (the list holds them in the sequence 0
/// thru n − 1), with the type `G_COI` if the mask has `INTERP_G_NODES`, else `COI`. Then each condition gets the type
/// of the data, the parameter (`params`, or else the data), the vector of a condition that is not `G_COI`, the g node
/// of a `G_COI`, the weight, and the duration. `order_interpolation_conditions` (0x98c950) fills the array +360 in the
/// sequence of the types, which the port does not keep.
///
/// # Panics
///
/// For the types `DERIV1_DIR` and `DERIV1_LEN` (5 and 6): their pairs (+224) come with task B.3.
fn interp_conditions(data: &SplineInput<'_>, params: &[f64]) -> Vec<InterpCondition> {
    let m = data.mask;
    let n = usize::try_from(data.interp_n).unwrap_or(0);
    let first = if m & INTERP_G_NODES != 0 { G_COI } else { COI };
    let mut conditions: Vec<InterpCondition> = (0..n)
        .map(|i| InterpCondition::new(i32::try_from(i).unwrap_or(i32::MAX), first))
        .collect();
    for (i, condition) in conditions.iter_mut().enumerate() {
        if m & INTERP_TYPES != 0 {
            condition.kind = data.interp.types[i];
        }
        condition.parameter = if params.is_empty() {
            data.interp.parameters[i]
        } else {
            params[i]
        };
        // `set_data` (0x622710) copies the parameter into +96.
        condition.original_parameter = condition.parameter;
        if m & INTERP_VECTORS != 0 && condition.kind != G_COI {
            condition.vector = data.interp.vectors[i];
        }
        // `set_data` (0x622710) also copies the vector of the data into +96.
        condition.original_vector = condition.vector;
        if m & INTERP_G_NODES != 0 && condition.kind == G_COI {
            condition.g_node = data.interp.g_nodes[i];
        }
        if m & INTERP_WEIGHTS != 0 {
            condition.weight = data.interp.weights[i];
        }
        if m & INTERP_DURATIONS != 0 {
            condition.duration = data.interp.durations[i];
        }
        assert!(
            !matches!(condition.kind, 5 | 6),
            "the pairs of the DERIV1_DIR and DERIV1_LEN conditions (0x98e670) come with task B.3"
        );
    }
    conditions
}

/// `DCM2_spline_g_node_data::calculate_parameters<DCM2_Chord_length_vec2>(types, points, params, indices, periodic,
/// out)` (0x9a4e80) with the parameters of the data. Return the result and the new parameters. O(n) in the
/// conditions.
///
/// The cumulative chord length c of each point of `indices` (`D3U_vec2::length` of the difference of two points)
/// maps to t0 + c (t1 − t0) / L, with the first and last parameters t0 and t1 of `indices` and the total length L,
/// limited by `minsd(maxsd(t0, t), t1)`. The map stops at the first point at the total length (|c − L| < `accuracy`),
/// and each later parameter is t1. The parameters before the first index are t0. A total length less than `accuracy`
/// gives `false` and the parameters of the data.
///
/// The conditions between two indices get the values of `gap_chord_parameters` (0x9a50b0 thru 0x9a517c): the line of
/// the chord length over the parameters, limited by the neighbours. Each condition after the last index
/// must have a parameter in `accuracy` of t1 (else `false` and the parameters of the data), and t1 becomes the
/// `maxsd` of the two.
///
/// A periodic spline (`periodic`) has n + 1 parameters and results: the last parameter is the end of the period P.
/// The total length gets the chord from the last point of `indices` back to the first (the length of the first
/// point − the last point), which goes into the result n. P takes the place of t1 in the scale, each result after
/// the first index maps to `minsd(maxsd(t0, t0 + c (P − t0) / L), P)` with no stop at the total length, and the result
/// n becomes P.
///
/// # Panics
///
/// For the branches that the measured adds do not reach (task B.3): fewer than two conditions, no parameters, and a
/// decreasing parameter.
#[must_use]
pub fn chord_length_parameters(
    points: &[[f64; 2]],
    params: &[f64],
    indices: &[usize],
    accuracy: f64,
    periodic: bool,
) -> (bool, Vec<f64>) {
    let n = points.len();
    assert!(
        n > 1 && !params.is_empty() && !indices.is_empty(),
        "calculate_parameters (0x9a4e80) with fewer than two conditions or no parameters comes with task B.3"
    );
    let mut out = vec![0.0; n + usize::from(periodic)];
    let k0 = indices[0];
    let first = params[k0];
    let mut last = first;
    let mut prev = points[k0];
    let mut prev_index = k0;
    // The cumulative length at the last index (`rbp`, 0x9a500c): 0.0 before the second index.
    let mut prev_sum = 0.0;
    for &i in &indices[1..] {
        let [x, y] = points[i];
        let d = d3u::geom::Vec2::new(x - prev[0], y - prev[1]).length();
        let sum = out[prev_index] + d;
        let span = params[i] - last;
        assert!(
            jbe(0.0, span),
            "calculate_parameters (0x9a4e80) with a decreasing parameter comes with task B.3"
        );
        if prev_index + 1 != i {
            gap_chord_parameters(
                &mut out,
                params,
                (prev_index, i),
                (last, params[i]),
                (d, span, sum),
                prev_sum,
                accuracy,
            );
        }
        out[i] = sum;
        prev = points[i];
        prev_index = i;
        last = params[i];
        prev_sum = sum;
    }
    let mut total = out[prev_index];
    // The conditions after the last index (0x9a51d0 thru 0x9a5207): each parameter must be in `accuracy` of the last
    // parameter (`comisd` with `jbe`, thus a NaN continues), which becomes `maxsd(t, last)`. Each gets the total length.
    for k in prev_index + 1..n {
        if !jbe((params[k] - last).abs(), accuracy) {
            return (false, params.to_vec());
        }
        last = maxsd(params[k], last);
        out[k] = total;
    }
    if periodic {
        // The period P (the last parameter) takes the place of the last parameter, and the closing chord goes into
        // the result n.
        last = params[n];
        let (a, b) = (points[k0], points[prev_index]);
        total += d3u::geom::Vec2::new(a[0] - b[0], a[1] - b[1]).length();
        out[n] = total;
    }
    let length = total - out[0];
    if !jbe(accuracy, length) {
        return (false, params.to_vec());
    }
    let scale = (last - first) / length;
    for value in &mut out[..=k0] {
        *value = first;
    }
    if periodic {
        for value in &mut out[k0 + 1..n] {
            let t = *value * scale + first;
            *value = minsd(maxsd(first, t), last);
        }
        out[n] = last;
        return (true, out);
    }
    let mut next = k0 + 1;
    while next < n {
        let c = out[next];
        if !jbe(accuracy, (c - total).abs()) {
            break;
        }
        let t = c * scale + first;
        out[next] = minsd(maxsd(first, t), last);
        next += 1;
    }
    for value in &mut out[next..] {
        *value = last;
    }
    (true, out)
}

/// The conditions between two chord points of [`chord_length_parameters`] (0x9a50b0 thru 0x9a517c): the entries
/// `a + 1` thru `b − 1` of `out` for the indices `(a, b)` with the parameters `(ta, tb)`, the chord length `d` from a to b,
/// the parameter span `span` = tb − ta, the cumulative length `sum` at b, and the cumulative length `prev_sum` at the
/// index before b (0.0 for the first pair). O(b − a).
///
/// The slope s is d/span if span > `accuracy` (`comisd` with `jbe`), else 0.0, and c₀ = out[a] − ta·s. For each
/// condition k in order, with t its parameter and the entry before it e = out[k − 1]:
///
/// - If `accuracy` > |t − tb| (`comisd` with `ja`): out[k] = `minsd(e, sum)` if e > sum, else `sum`.
/// - Else v = `prev_sum` if `accuracy` > |t − ta|, else t·s + c₀. Then out[k] = `minsd(maxsd(e, v), sum)`.
fn gap_chord_parameters(
    out: &mut [f64],
    params: &[f64],
    (a, b): (usize, usize),
    (ta, tb): (f64, f64),
    (d, span, sum): (f64, f64, f64),
    prev_sum: f64,
    accuracy: f64,
) {
    let slope = if jbe(span, accuracy) { 0.0 } else { d / span };
    let offset = out[a] - ta * slope;
    for k in a + 1..b {
        let t = params[k];
        let before = out[k - 1];
        out[k] = if accuracy > (t - tb).abs() {
            if before > sum { minsd(before, sum) } else { sum }
        } else {
            let v = if accuracy > (t - ta).abs() {
                prev_sum
            } else {
                t * slope + offset
            };
            minsd(maxsd(before, v), sum)
        };
    }
}

/// `DCM2_spline_g_node_data::find_interpolating_knot_vector(false, order, knots)` (0x98a7f0) for a spline that is
/// not periodic. Return the knots. O(n²) in the conditions.
///
/// 1. The distinct parameters: a group holds the next conditions in the list with a parameter of t + (|t| + 1) tol or
///    less, with the parameter t of the first condition of the group and the tolerance of the manager globals +104.
///    A pass for the freedoms 2, then a pass for the freedoms 1 ([`n_dof`]), add t one time for each 2 freedoms of the
///    pass, and one time for a remainder of 1.
/// 2. The first `order` knots are the first distinct parameter. Each knot at an index of the number of distinct
///    parameters or more is the last distinct parameter.
/// 3. Each other knot k is the average of `order − 1` distinct parameters: the sum from 0.0 of the distinct parameters
///    k − `order` + 1 thru k − 1, in that sequence (`addsd`), divided by `order − 1` (`cvtsi2sd` and `divsd`, 0x98ac80
///    thru 0x98acd3). With `order` 1 the sum has no term, thus the knot is 0/0.
///
/// The knots of step 3 occur only with more distinct parameters than `order`. The port has no measurement of them.
#[must_use]
pub fn interpolating_knots(conditions: &[InterpCondition], order: usize, tol: f64) -> Vec<f64> {
    let distinct = distinct_parameters(conditions, tol);
    let count = distinct.len() + order;
    let mut knots = vec![0.0; count];
    let ends = order.min(count);
    for knot in &mut knots[..ends] {
        *knot = distinct[0];
    }
    // The degree as the divisor: `cvtsi2sd` of the int `order − 1`.
    let divisor = f64::from(i32::try_from(order).expect("the order of a spline fits an int") - 1);
    for k in ends..count {
        knots[k] = if distinct.len() <= k {
            distinct[distinct.len() - 1]
        } else {
            let first = (k + 1).saturating_sub(order);
            distinct[first..k].iter().fold(0.0, |sum, &t| sum + t) / divisor
        };
    }
    knots
}

/// `find_interpolating_knot_vector(true, order, knots)` (0x98a7f0, the decompiled lines 370 thru 578) for a periodic
/// spline with the period end `period` (the node data +368). Return the d + 2 order − 1 knots of the d distinct
/// parameters. O(m²) in the m conditions.
///
/// 1. The distinct parameters of the conditions (as [`interpolating_knots`]), then the period end as the parameter
///    d.
/// 2. The knots order − 1 thru order − 1 + d: the distinct parameter 0, then for each k from 0 thru d − 1 the
///    parameter k + 1 itself if the order is even or k = d − 1, else the mean (t_{k+1} + t_{k+2}) × 0.5.
/// 3. A walk from the knot order + d − 1 down to the knot order: at a pair of equal knots (|a − b| ≤ `maxsd(tol,
///    maxsd(|a|, |b|) tol)`), the knot before the pair becomes the blend f k_{order + j − 2} + g k_{order + j − 1}, or
///    after a pair of different knots of a periodic spline the knot of the pair blends with the knot after it. The
///    factors f and g are 0.25 and 0.75 for a Hermite spline ([`hermite_spline`]), else 0.5 and 0.5. At the knot
///    order with equal knots, the knots order thru order + d − 2 move down by one and the last of them blends with the
///    knot after it (the decompiled lines 520 thru 557).
/// 4. The wrap, with u = d + order: for i from 0 thru order − 2, the knot order − 2 − i gets k_{order − 1 − i} −
///    (k_{u − 1 − i} − k_{u − 2 − i}), and the knot u + i gets (k_{order + i} − k_{order − 1 + i}) + k_{u − 1 + i}.
///
/// # Panics
///
/// For no condition (the original reads the parameter of an empty list).
#[must_use]
pub fn periodic_interpolating_knots(conditions: &[InterpCondition], order: usize, period: f64, tol: f64) -> Vec<f64> {
    let mut distinct = distinct_parameters(conditions, tol);
    let d = distinct.len();
    distinct.push(period);
    let mut k = vec![0.0; d + 2 * order - 1];
    let odd = order % 2 == 1;
    let mut at = order - 1;
    for j in 0..=d {
        // The index k of the original runs from −1 thru d − 1: j = k + 1.
        k[at] = if j == 0 || !odd || j == d {
            distinct[j]
        } else {
            (distinct[j] + distinct[j + 1]) * 0.5
        };
        at += 1;
    }
    let (f, g) = if hermite_spline(conditions, tol) {
        (0.25, 0.75)
    } else {
        (0.5, 0.5)
    };
    if d > 0 {
        let mut different = false;
        let mut j = d - 1;
        loop {
            let (a, b) = (k[order + j - 1], k[order + j]);
            let band = maxsd(tol, maxsd(a.abs(), b.abs()) * tol);
            if (a - b).abs() > band {
                different = true;
            } else if different {
                different = false;
                k[order + j] = k[order + 1 + j] * f + b * g;
            } else if j == 0 {
                shift_equal_first_knots(&mut k, order, d, f, g);
                break;
            } else {
                k[order + j - 1] = k[order + j - 2] * f + a * g;
            }
            if j == 0 {
                break;
            }
            j -= 1;
        }
    }
    let top = d + order;
    for i in 0..order.saturating_sub(1) {
        let lo = order - 2 - i;
        k[lo] = k[lo + 1] - (k[top - 1 - i] - k[top - 2 - i]);
        k[top + i] = k[order + i] - k[order - 1 + i] + k[top - 1 + i];
    }
    k
}

/// The step 3 of [`periodic_interpolating_knots`] at the knot `order` with equal knots (0x98acdc thru 0x98ad72): the
/// knots order thru order + d − 2 move down by one, and the knot order + d − 2 becomes f k_{order + d − 1} + g x.
/// x is the value that the move writes last, or the knot order − 1 for d ≤ 2 (the original keeps the register of the
/// move, which has no move for d ≤ 2). O(d).
fn shift_equal_first_knots(k: &mut [f64], order: usize, d: usize, f: f64, g: f64) {
    if d <= 2 {
        let x = k[order - 1];
        k[order] = f * k[order + 1] + g * x;
        return;
    }
    for i in 0..d - 2 {
        k[order + i] = k[order + i + 1];
    }
    let x = k[order + d - 2];
    k[order + d - 2] = f * k[order + d - 1] + g * x;
}

/// `DCM2_spline_g_node_data::hermite_spline()` (0x98a6a0): `true` if each group of conditions at one parameter has one
/// point (the types 0 and 1) and one first derivative (the types 2 and 5, with any number of the type 6). A group holds
/// the next conditions with a parameter of t + (|t| + 1) tol or less, with the parameter t of the condition before.
/// Any other type gives `false`. O(m) in the m conditions.
///
/// # Panics
///
/// For no condition (the original reads the parameter of an empty list).
#[must_use]
pub fn hermite_spline(conditions: &[InterpCondition], tol: f64) -> bool {
    let mut point = false;
    let mut derivative = false;
    let mut previous = conditions[0].parameter;
    for c in conditions {
        let mut t = c.parameter;
        if t <= (t.abs() + 1.0) * tol + previous {
            match c.kind {
                0 | 1 => {
                    if point {
                        return false;
                    }
                    point = true;
                }
                2 | 5 => {
                    if derivative {
                        return false;
                    }
                    derivative = true;
                }
                6 => {}
                _ => return false,
            }
            t = previous;
        } else {
            derivative &= point;
            if !derivative {
                return false;
            }
            match c.kind {
                0 | 1 => {
                    point = true;
                    derivative = false;
                }
                2 | 5 => point = false,
                6 => {
                    derivative = false;
                    point = false;
                }
                _ => return false,
            }
        }
        previous = t;
    }
    true
}

/// The distinct parameters of `find_interpolating_knot_vector` (0x98a7f0, the decompiled lines 120 thru 180): a group
/// holds the next conditions in the list with a parameter of t + (|t| + 1) tol or less, with the parameter t of the
/// first condition of the group. A pass for the freedoms 2, then a pass for the freedoms 1 ([`n_dof`]), add t one time
/// for each 2 freedoms of the pass, and one time for a remainder of 1. O(m²) in the m conditions.
fn distinct_parameters(conditions: &[InterpCondition], tol: f64) -> Vec<f64> {
    let mut distinct = Vec::with_capacity(conditions.len() + 1);
    let mut i = 0;
    while i < conditions.len() {
        let t = conditions[i].parameter;
        let band = (t.abs() + 1.0) * tol;
        let mut end = i;
        for freedoms in [2, 1] {
            let mut sum = 0;
            end = i;
            while end < conditions.len() {
                let c = &conditions[end];
                if c.parameter > t + band {
                    break;
                }
                if n_dof(c.kind) == freedoms {
                    sum += n_dof(c.kind);
                    if sum > 1 {
                        distinct.push(t);
                        sum = 0;
                    }
                }
                end += 1;
            }
            if sum == 1 {
                distinct.push(t);
            }
        }
        i = end;
    }
    distinct
}

/// `DCM2_spline_g_node_data::find_initial_control_points(n, order, false, knots, out)` (0x98d060) for a new spline
/// (its curve has no control point) that is not periodic. Return the n control points. O(n (order + log m)) for m
/// conditions.
///
/// The points come from the `COI` and `G_COI` conditions, in the sequence of the list. For each control point i, the
/// knot average s = (knots[i + 1] + ... + knots[i + order − 1]) / (order − 1) (a sum from 0.0 in this sequence) finds
/// its interval of parameters (a, b) by a binary search. The control point is `P(a) + r (P(b) − P(a))` with `r = (s −
/// t(a)) / (t(b) − t(a))`, or r = 0 if the interval is `tol` or less.
///
/// A periodic spline (`period` is the end of the period P, the node data +368) maps s into the period first: s + (P −
/// t0) if t0 > s (`comisd` with `jbe`), else s − (P − t0) if s > P, with the first parameter t0. Its search starts with
/// the interval (t0, P) and the upper index m, and the upper index m gives the first point.
///
/// # Panics
///
/// For fewer than two points (the box path) and for an order less than 2: task B.3.
#[must_use]
pub fn initial_control_points(
    conditions: &[InterpCondition],
    knots: &[f64],
    order: usize,
    n: usize,
    tol: f64,
    period: Option<f64>,
) -> Vec<[f64; 2]> {
    let (params, points): (Vec<f64>, Vec<[f64; 2]>) = conditions
        .iter()
        .filter(|c| matches!(c.kind, COI | G_COI))
        .map(|c| (c.parameter, c.vector))
        .unzip();
    let count = points.len();
    assert!(
        count > 1 && order > 1,
        "find_initial_control_points (0x98d060) with one point or an order of 1 comes with task B.3"
    );
    let (lo, hi) = (params[0], period.unwrap_or(params[count - 1]));
    let divisor = f64::from(u32::try_from(order - 1).unwrap_or(u32::MAX));
    (0..n)
        .map(|i| {
            let mut s = 0.0;
            for knot in &knots[i + 1..i + order] {
                s += knot;
            }
            s /= divisor;
            let mut b = count - 1;
            if period.is_some() {
                b = count;
                if !jbe(lo, s) {
                    s += hi - lo;
                } else if s > hi {
                    s -= hi - lo;
                }
            }
            let mut a = 0;
            let (mut below, mut above) = (lo, hi);
            while b - a > 1 {
                let mid = usize::midpoint(a, b);
                let t = params[mid];
                if s < t {
                    above = t;
                    b = mid;
                } else {
                    below = t;
                    a = mid;
                }
            }
            let span = above - below;
            let r = if span <= tol { 0.0 } else { (s - below) / span };
            let pa = points[a];
            let pb = if b < count { points[b] } else { points[0] };
            let d = [pb[0] - pa[0], pb[1] - pa[1]];
            [pa[0] + r * d[0], pa[1] + r * d[1]]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::BsStatus;

    use super::*;
    use crate::model::kinds::GeometryKind;
    use crate::model::view::ApplyState;
    use crate::system::spline::InterpInput;
    use crate::system::spline_shape::tests::translation;
    use crate::system::test_app::{Shape, TestApp};

    /// The relative tolerance of the manager globals +104 in `x2_comsol_spline`.
    const TOL: f64 = f64::from_bits(0x3ce4_0000_0000_0000);

    /// The points 6 thru 9 of `x2_comsol_spline`, as `point_point` gives them.
    const POINTS: [[u64; 2]; 4] = [
        [0x3fb9_9999_9999_999a, 0xbfb9_9999_9999_999a],
        [0x3fe9_9999_9999_999a, 0x3fe3_3333_3333_3333],
        [0x3ff9_9999_9999_999a, 0x3fd9_9999_9999_999a],
        [0x4003_3333_3333_3333, 0x3ff0_0000_0000_0000],
    ];

    fn points(first: [f64; 2]) -> Vec<[f64; 2]> {
        let mut points: Vec<[f64; 2]> = POINTS.iter().map(|p| p.map(f64::from_bits)).collect();
        points[0] = first;
        points
    }

    fn bits(values: &[f64]) -> Vec<u64> {
        values.iter().map(|v| v.to_bits()).collect()
    }

    fn conditions(points: &[[f64; 2]], params: &[f64]) -> Vec<InterpCondition> {
        points
            .iter()
            .zip(params)
            .enumerate()
            .map(|(i, (&vector, &parameter))| InterpCondition {
                parameter,
                vector,
                ..InterpCondition::new(i32::try_from(i).expect("a small index"), G_COI)
            })
            .collect()
    }

    #[test]
    fn the_freedoms_of_the_condition_types_are_the_table_of_the_original() {
        let freedoms: Vec<i32> = (-1..=7).map(n_dof).collect();
        assert_eq!(freedoms, [0, 2, 2, 2, 2, 1, 1, 1, 0]);
    }

    /// The parameters of the adds of the splines 10 and 30 (`gdb`, the output of 0x9a5a50).
    #[test]
    fn the_chord_lengths_give_the_measured_parameters() {
        let accuracy = SPLINE_CONSTRUCTOR_LIMITS.accuracy(TOL);
        assert_eq!(accuracy.to_bits(), 0x3cf4_0000_0000_0000);
        let first = points(POINTS[0].map(f64::from_bits));
        let data = [0.0, 0.351_723_096_608_112_85, 0.644_706_018_983_531_7, 1.0];
        let (ok, params) = chord_length_parameters(&first, &data, &[0, 1, 2, 3], accuracy, false);
        assert!(ok);
        assert_eq!(
            bits(&params),
            [0, 0x3fd6_82a1_974b_8017, 0x3fe4_a16e_8462_322b, 0x3ff0_0000_0000_0000]
        );
        let origin = points([0.0, 0.0]);
        let data = [0.0, 0.354_029_781_589_297_54, 0.645_970_218_410_702_5, 1.0];
        let (ok, params) = chord_length_parameters(&origin, &data, &[0, 1, 2, 3], accuracy, false);
        assert!(ok);
        assert_eq!(
            bits(&params),
            [0, 0x3fd6_a86c_876f_1b8b, 0x3fe4_abc9_bc48_723b, 0x3ff0_0000_0000_0000]
        );
    }

    #[test]
    fn points_at_one_position_keep_the_parameters_of_the_data() {
        let same = vec![[1.0, 2.0]; 3];
        let (ok, params) = chord_length_parameters(&same, &[0.0, 0.5, 1.0], &[0, 1, 2], 1.0e-15, false);
        assert!(!ok);
        assert_eq!(params, [0.0, 0.5, 1.0]);
    }

    #[test]
    fn four_distinct_parameters_of_a_cubic_give_the_bezier_knots() {
        let c = conditions(&points([0.0, 0.0]), &[0.0, 0.35, 0.65, 1.0]);
        assert_eq!(
            interpolating_knots(&c, 4, TOL),
            [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]
        );
        // Two conditions of one freedom at one parameter give one distinct parameter: 0, 0.5, and 1 give six knots
        // for a quadratic.
        let mut c = conditions(&points([0.0, 0.0]), &[0.0, 0.5, 0.5, 1.0]);
        c[1].kind = 4;
        c[2].kind = 4;
        assert_eq!(interpolating_knots(&c, 3, TOL), [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
    }

    #[test]
    fn more_distinct_parameters_than_the_order_give_the_averaged_knots() {
        // A quadratic: the knot 3 is (0.35 + 0.65) / 2.
        let c = conditions(&points([0.0, 0.0]), &[0.0, 0.35, 0.65, 1.0]);
        let knots = interpolating_knots(&c, 3, TOL);
        assert_eq!(knots, [0.0, 0.0, 0.0, (0.0 + 0.35 + 0.65) / 2.0, 1.0, 1.0, 1.0]);
        // A cubic with six distinct parameters: the knots 4 and 5 average three parameters each.
        let p = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0];
        let c = conditions(&[[0.0, 0.0]; 6], &p);
        let knots = interpolating_knots(&c, 4, TOL);
        let average = |a: usize| (0.0 + p[a] + p[a + 1] + p[a + 2]) / 3.0;
        assert_eq!(knots, [0.0, 0.0, 0.0, 0.0, average(1), average(2), 1.0, 1.0, 1.0, 1.0]);
    }

    /// The first control points of the adds of the splines 10 and 30 (`gdb`, at the entry of 0x990e80).
    #[test]
    fn the_knot_averages_give_the_measured_first_control_points() {
        let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let params = [
            0.0,
            f64::from_bits(0x3fd6_82a1_974b_8017),
            f64::from_bits(0x3fe4_a16e_8462_322b),
            1.0,
        ];
        let c = conditions(&points(POINTS[0].map(f64::from_bits)), &params);
        let first: Vec<[u64; 2]> = initial_control_points(&c, &knots, 4, 4, TOL, None)
            .iter()
            .map(|p| p.map(f64::to_bits))
            .collect();
        assert_eq!(
            first,
            [
                POINTS[0],
                [0x3fe8_6dc7_36e2_d92c, 0x3fe2_0760_d07c_72c5],
                [0x3ffa_6423_69bb_e468, 0x3fdb_f937_0a00_7a03],
                POINTS[3],
            ]
        );
        let params = [
            0.0,
            f64::from_bits(0x3fd6_a86c_876f_1b8b),
            f64::from_bits(0x3fe4_abc9_bc48_723b),
            1.0,
        ];
        let c = conditions(&points([0.0, 0.0]), &params);
        let first: Vec<[u64; 2]> = initial_control_points(&c, &knots, 4, 4, TOL, None)
            .iter()
            .map(|p| p.map(f64::to_bits))
            .collect();
        assert_eq!(
            first,
            [
                [0, 0],
                [0x3fe8_1a7a_9fdd_d5c4, 0x3fe2_13db_f7e6_6053],
                [0x3ffa_5929_1677_7b83, 0x3fdb_d848_1033_3f56],
                POINTS[3],
            ]
        );
    }

    /// The data of COMSOL for an `InterpolationCurve`: the mask 0x17e06f.
    fn interpolating<'a>(nodes: &'a [Option<Id<GNode>>], params: &'a [f64], types: &'a [i32]) -> SplineInput<'a> {
        const ZERO: [[f64; 2]; 4] = [[0.0; 2]; 4];
        const DURATIONS: [i32; 4] = [ALWAYS; 4];
        const V_NODES: [bool; 8] = [false; 8];
        SplineInput {
            mask: 0x17_e06f,
            given: INTERP_G_NODES
                | INTERP_V_NODES
                | INTERP_VECTORS
                | INTERP_PARAMETERS
                | INTERP_TYPES
                | INTERP_DURATIONS,
            rigidity: 3,
            dependence: 1,
            parameterisation: 2,
            degree: 3,
            interp_n: i32::try_from(types.len()).expect("a small count"),
            interp: InterpInput {
                g_nodes: nodes,
                v_nodes: &V_NODES[..2 * types.len()],
                vectors: &ZERO[..types.len()],
                parameters: params,
                types,
                weights: &[],
                durations: &DURATIONS[..types.len()],
            },
            ..SplineInput::default()
        }
    }

    fn system() -> (System<TestApp>, Vec<Option<Id<GNode>>>) {
        let mut app = TestApp::default();
        for (i, p) in POINTS.iter().enumerate() {
            app.shapes.insert(i + 6, Shape::Point(p.map(f64::from_bits)));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let nodes = (6..10)
            .map(|i| Some(s.add_g(AppPtr::from_addr(i)).expect("a point")))
            .collect();
        s.app.take_log();
        (s, nodes)
    }

    /// The periodic interpolating spline of the hand session of the `feat` seed 1748 (the geometry 30): four `G_COI`
    /// conditions at the parameters 0, 0.25, 0.5, and 0.75, the period end 1, and the degree 3. The knots and the
    /// control points at the entry of `update_spline_geometry` (0x5dbd20, `gdb`, the second periodic call): the chord
    /// length parameters, the wrap of the knots, and the last three control points are the first three.
    #[test]
    fn the_periodic_add_of_the_feat_seed_1748_gives_the_measured_curve() {
        let mut app = TestApp::default();
        let positions = [
            [171.531, -19.513],
            [170.547, -18.459],
            [169.514, -19.496],
            [170.524, -20.528],
        ];
        for (i, &p) in positions.iter().enumerate() {
            app.shapes.insert(i + 26, Shape::Point(p));
        }
        let mut s = System::new(app, 1.0e-6, 100.0);
        let nodes: Vec<Option<Id<GNode>>> = (26..30)
            .map(|i| Some(s.add_g(AppPtr::from_addr(i)).expect("a point")))
            .collect();
        let params = [0.0, 0.25, 0.5, 0.75, 1.0];
        let data = SplineInput {
            periodicity: 1,
            ..interpolating(&nodes, &params, &[G_COI; 4])
        };
        let added = s.add_spline_g(AppPtr::from_addr(30), &data);
        assert_eq!((added.status, added.bad_mask), (BsStatus::Ok, 0));
        let spline = s.spline(added.node.expect("a spline"));
        assert!(spline.periodic);
        assert_eq!(spline.period, 1.0);
        let knots: Vec<u64> = spline.curve.knots.iter().map(|k| k.to_bits()).collect();
        assert_eq!(
            knots,
            [
                0xbfe8_0424_838d_bdf2,
                0xbfdf_d2d3_6556_0912,
                0xbfcf_aa87_530b_e7e4,
                0,
                0x3fcf_ef6d_f1c9_0837,
                0x3fe0_1696_4d54_fb77,
                0x3fe8_155e_2b3d_0607,
                0x3ff0_0000_0000_0000,
                0x3ff3_fded_be39_2107,
                0x3ff8_0b4b_26aa_7dbc,
                0x3ffc_0aaf_159e_8304,
            ]
        );
        let points: Vec<[u64; 2]> = spline
            .curve
            .points
            .iter()
            .map(|p| [p[0].to_bits(), p[1].to_bits()])
            .collect();
        let first = [
            [0x4065_50a6_0196_8ef0, 0xc035_097c_fde0_0af0],
            [0x4065_80d1_595a_6838, 0xc033_84bd_f2ba_5d66],
            [0x4065_51a6_896f_8fa3, 0xc031_eef1_0240_8b53],
            [0x4065_1fff_5e4f_8fb3, 0xc033_7d5f_f324_cd04],
        ];
        assert_eq!(points[..4], first);
        assert_eq!(points[4..], first[..3]);
    }

    #[test]
    fn the_add_of_an_interpolating_spline_reads_the_points_and_solves_the_control_points() {
        let (mut s, nodes) = system();
        let params = [0.0, 0.351_723_096_608_112_85, 0.644_706_018_983_531_7, 1.0];
        let data = interpolating(&nodes, &params, &[G_COI; 4]);
        let added = s.add_spline_g(AppPtr::from_addr(10), &data);
        assert_eq!((added.status, added.bad_mask), (BsStatus::Ok, 0));
        assert_eq!(
            s.app.take_log(),
            ["point_point(6)", "point_point(7)", "point_point(8)", "point_point(9)"]
        );
        // The control points at the entry of `update_spline_geometry` (0x5dbd20) of the spline 10 (`gdb`), and the
        // scale of the box of the first control points.
        let curve = &s.spline(added.node.expect("a spline")).curve;
        let points: Vec<[u64; 3]> = curve.points.iter().map(|p| p.map(f64::to_bits)).collect();
        let one = 1.0_f64.to_bits();
        assert_eq!(
            points,
            [
                [POINTS[0][0], POINTS[0][1], one],
                [0x3fdf_1ce0_63d9_54be, 0x3ffa_3aa5_a311_c8a4, one],
                [0x3ffe_1be5_856a_92ad, 0xbfe3_0c84_951e_4f41, one],
                [POINTS[3][0], POINTS[3][1], one],
            ]
        );
        assert_eq!(curve.knots, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        // The manager globals +296 and +304 after the solve (`gdb`).
        let scale = s.globals.spline_scale.map(f64::to_bits);
        assert_eq!(scale, [0x3fd7_6d77_b174_d9c9, 0x3fab_15b5_73ea_b366]);
        let (g, spline) = s
            .geometries
            .iter()
            .find_map(|(_, geometry)| geometry.spline.as_deref().map(|spline| (geometry.app, spline)))
            .expect("the spline");
        assert_eq!(g.addr(), 10);
        let indices: Vec<i32> = spline.conditions.iter().map(|c| c.index).collect();
        assert_eq!(indices, [0, 1, 2, 3]);
        assert_eq!(spline.conditions[1].parameter.to_bits(), 0x3fd6_82a1_974b_8017);
        assert_eq!(spline.conditions[3].vector, POINTS[3].map(f64::from_bits));
        assert_eq!((spline.mask, spline.control_nodes.len()), (0x17_e06f, 4));
        // The point gets the spline, then the spline gets the point.
        let point = nodes[0].expect("a point");
        assert_eq!(s.g_nodes[point].app_g_nodes.len(), 1);
    }

    #[test]
    fn the_initialise_of_a_condition_keeps_its_status_in_the_first_iteration() {
        let mut c = InterpCondition::new(0, G_COI);
        c.solve_status = 3;
        c.initialise(0, 2);
        assert_eq!(
            (c.previous_statuses, c.solve_status, c.last_command_9),
            ([0, 0], 0, false)
        );
        c.solve_status = 3;
        c.initialise(1, 9);
        assert_eq!(
            (c.previous_statuses, c.solve_status, c.last_command_9),
            ([3, 3], 0, true)
        );
        c.initialise(0, 2);
        assert!(c.last_command_9, "the original does not clear the byte +216");
    }

    /// The add of the spline 10 of `x2_comsol_spline`. Return the system, the spline, and its partition.
    #[test]
    fn an_update_of_an_interpolating_spline_with_the_rationality_gives_bad_data_and_its_bit() {
        // The record of the api seed 3: `DCM_update_spline` of the mask 0x17e06f gives `BAD_DATA` and the second mask
        // 4, because the data and the node data have no control g node or vector.
        let (mut s, g, _) = added();
        let nodes: Vec<_> = s.spline(g).conditions.iter().map(|c| c.g_node).collect();
        let params = [0.0, 0.361_657_621_677_470_5, 0.685_852_021_469_182_1, 1.0];
        let curve = s.spline(g).curve.clone();
        let changed = s.update_spline(g, Some(&interpolating(&nodes, &params, &[G_COI; 4])));
        assert_eq!(
            changed,
            super::super::spline::SplineChange {
                status: dcm_types::enums::BsStatus::BadData,
                bad_mask: Some(RATIONALITY)
            }
        );
        assert_eq!(s.spline(g).curve, curve);
        let replaced = s.replace_spline(g, Some(&interpolating(&nodes, &params, &[G_COI; 4])));
        assert_eq!(replaced.bad_mask, Some(RATIONALITY));
    }

    #[test]
    fn the_knot_check_needs_increasing_knots_and_distinct_ends() {
        let tol = 1.0e-8;
        let cubic = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        assert!(super::super::spline_replace::check_knot_vector(4, 8, &cubic, tol));
        assert!(!super::super::spline_replace::check_knot_vector(3, 8, &cubic, tol));
        let down = [0.0, 0.0, 0.0, 0.0, 1.0, 0.5, 1.0, 1.0];
        assert!(!super::super::spline_replace::check_knot_vector(4, 8, &down, tol));
        let flat = [0.0; 8];
        assert!(!super::super::spline_replace::check_knot_vector(8, 8, &flat, tol));
    }

    fn added() -> (System<TestApp>, Id<GNode>, Id<Partition>) {
        let (mut s, nodes) = system();
        let params = [0.0, 0.351_723_096_608_112_85, 0.644_706_018_983_531_7, 1.0];
        let g = s
            .add_spline_g(AppPtr::from_addr(10), &interpolating(&nodes, &params, &[G_COI; 4]))
            .node
            .expect("a spline");
        let p = s.partition_of(g);
        (s, g, p)
    }

    #[test]
    fn the_process_of_an_interpolating_spline_makes_the_nodes_of_each_condition() {
        // Measured with gdb in x2_comsol_spline: for each condition from the head of the list, a DEPENDENCE (15) and a
        // COINCIDENT (6), and at the two ends the PARAMETER_VALUE (46) of the fixed parameter. Four rows of the fast
        // solver.
        let (mut s, g, p) = added();
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.process_spline_g_nodes(p));
        let list = s.partitions[p].system_dimensions;
        let d = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, list);
        let kinds: Vec<i32> = d.iter().rev().map(|&x| s.d_nodes[x].kind.0).collect();
        assert_eq!(kinds, [15, 6, 46, 15, 6, 15, 6, 15, 6, 46]);
        let numbers: Vec<_> = d.iter().rev().map(|&x| s.d_nodes[x].creation_number).collect();
        assert!(numbers.windows(2).all(|w| w[1] == w[0] + 1));
        let spline = s.spline(g);
        for c in &spline.conditions {
            let point = c.g_node.expect("a G_COI condition");
            let dependence = c.dependence.expect("a DEPENDENCE");
            let coincidence = c.coincidence.expect("a COINCIDENT");
            for h in [dependence, coincidence] {
                assert_eq!(s.bonds[h].g_node, g, "the first bond is on the spline");
                assert_eq!(s.other_node(h), point);
            }
            let end = s.d_nodes[s.bonds[coincidence].d_node].data.parameters[0].expect("a help parameter");
            assert_eq!(
                end.help.base.to_bits(),
                c.parameter.to_bits(),
                "the base is the parameter"
            );
        }
        assert_eq!(spline.condition_order, [0, 1, 2, 3]);
        let rows = &spline.fast_solver.as_ref().expect("a fast solver").rows;
        assert_eq!(rows.len(), 4);
        assert!(s.control_point(g, 0).is_none());
        // The clean up of the node data writes null into the bonds of the conditions.
        s.spline_clean_up(g);
        let spline = s.spline(g);
        assert!(
            spline
                .conditions
                .iter()
                .all(|c| c.dependence.is_none() && c.coincidence.is_none())
        );
        assert!(spline.condition_order.is_empty() && spline.fast_solver.is_some());
    }

    #[test]
    fn the_conditions_go_into_the_order_of_their_types() {
        let mut c = conditions(&points([0.0, 0.0]), &[0.0, 0.35, 0.65, 1.0]);
        c[0].kind = 2;
        c[2].kind = COI;
        assert_eq!(interpolation_order(&c), [2, 1, 3, 0]);
        c[1].kind = 9;
        assert_eq!(interpolation_order(&c), [2, 3, 0]);
    }

    /// A `COI` condition with the duration `ALWAYS` gets a fixed internal point at its vector, with the identity class
    /// −1, and the DEPENDENCE from the spline to it (the case 0 of `process_interp_dependent`, 0x627ab0).
    #[test]
    fn a_coi_condition_gets_a_fixed_internal_point() {
        let (mut s, g, p) = added();
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        let c = &mut s.spline_mut(g).conditions[1];
        c.kind = COI;
        c.g_node = None;
        c.vector = [0.25, -1.5];
        c.duration = ALWAYS;
        s.process_spline_g_nodes(p);
        let h = s.spline(g).conditions[1].dependence.expect("a DEPENDENCE");
        assert_eq!(s.bonds[h].g_node, g, "the first bond is on the spline");
        let point = s.other_node(h);
        assert_eq!(
            s.d_nodes[s.bonds[h].d_node].kind,
            crate::model::kinds::ConstraintKind::DEPENDENCE
        );
        assert!(s.geometry(point).internal);
        assert_eq!(s.g_nodes[point].identity_class, -1);
        assert_eq!(s.g_nodes[point].fixed, crate::system::nodes::FixedState::FIXED);
        assert_eq!(
            s.geometry(point).cached,
            Some(crate::model::geometry::GeometryValue::Point {
                position: d3u::geom::Vec2::new(0.25, -1.5)
            })
        );
    }

    #[test]
    #[should_panic(expected = "the internal condition of add_internal_interpolation_conditions (0x99fbe0)")]
    fn an_odd_number_of_freedoms_at_one_parameter_stops() {
        let (mut s, g, p) = added();
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        s.spline_mut(g).conditions[1].kind = 5;
        s.process_spline_g_nodes(p);
    }

    #[test]
    fn conditions_with_no_dependence_add_no_underdefined_line() {
        let (s, _, p) = added();
        assert_eq!(s.underdefined_condition_lines(p), 0);
    }

    #[test]
    fn the_points_of_the_conditions_count_no_underdefined_line() {
        let (mut s, _, p) = added();
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.process_spline_g_nodes(p));
        assert_eq!(s.underdefined_condition_lines(p), 0);
    }

    #[test]
    #[should_panic(
        expected = "a line of the depg (0x622cc0) of a condition in the first loop of underdefined_system_nodes"
    )]
    fn a_condition_with_a_dependence_to_a_line_stops_the_underdefined_lines() {
        let (mut s, g, p) = added();
        s.app.shapes.insert(20, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let line = s.add_g(AppPtr::from_addr(20)).expect("a line");
        let list = s.partitions[p].system_dimensions;
        let d = s.make_unpruned_constraint(g, line, crate::model::kinds::ConstraintKind::DEPENDENCE, list);
        s.spline_mut(g).conditions[0].dependence = Some(s.d_nodes[d].bonds[0]);
        let _ = s.underdefined_condition_lines(p);
    }

    #[test]
    fn the_prune_between_parametric_bonds_prunes_the_coincidents_and_the_parameter_values_of_the_conditions() {
        // The end state that gdb measured in the first re_evaluate of x2_comsol_spline: each COINCIDENT and each
        // PARAMETER_VALUE has the status 14 and the bit 2 of +296, and the four DEPENDENCE nodes do not change.
        let (mut s, _, p) = added();
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.process_spline_g_nodes(p));
        let list = s.partitions[p].system_dimensions;
        s.app.take_log();
        assert!(s.prune_between_parametric_bonds(list));
        assert!(s.app.take_log().is_empty());
        let d = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, list);
        let state: Vec<(i32, u32, i32)> = d
            .iter()
            .rev()
            .map(|&x| (s.d_nodes[x].kind.0, s.d_nodes[x].flags, s.d_nodes[x].s_status[0]))
            .collect();
        assert_eq!(
            state,
            [
                (15, 0, 1),
                (6, 0x32, 14),
                (46, 0x2, 14),
                (15, 0, 1),
                (6, 0x2, 14),
                (15, 0, 1),
                (6, 0x2, 14),
                (15, 0, 1),
                (6, 0x32, 14),
                (46, 0x2, 14),
            ]
        );
    }

    /// The model of [`added`] after `process_spline_g_nodes`: each condition has a DEPENDENCE to its point.
    fn processed() -> (System<TestApp>, Id<GNode>) {
        let (mut s, g, p) = added();
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        assert!(s.process_spline_g_nodes(p));
        s.app.take_log();
        (s, g)
    }

    /// The control points that the state 5 of the first `re_evaluate` of `x2_comsol_spline` writes into the
    /// `InterpolationCurve` (`gdb`, the result of 0x990e80).
    const STATE_5: [[u64; 2]; 4] = [
        [0x3fb9_b809_e9c7_0b8a, 0xbfb9_490c_4649_6456],
        [0x3fdf_28d5_1964_7f28, 0x3ffa_3f5a_4c65_4b99],
        [0x3ffe_1d98_b8a1_231c, 0xbfe3_0491_a2fe_dbd3],
        [0x4003_3494_fa1c_4fa1, 0x3ff0_0383_38ae_8cd0],
    ];

    /// The control points that the state 4 of the same `re_evaluate` writes after the state 5 (`gdb`).
    const STATE_4: [[u64; 2]; 4] = [
        [0x3fb9_9999_9999_999a, 0xbfb9_9999_9999_999a],
        [0x3fdf_1ce0_63d9_54c1, 0x3ffa_3aa5_a311_c8a4],
        [0x3ffe_1be5_856a_92ad, 0xbfe3_0c84_951e_4f41],
        [0x4003_3333_3333_3333, 0x3ff0_0000_0000_0000],
    ];

    fn curve_bits(s: &System<TestApp>, g: Id<GNode>) -> Vec<[u64; 2]> {
        s.spline(g)
            .curve
            .points
            .iter()
            .map(|p| {
                assert_eq!(p[2].to_bits(), 1.0_f64.to_bits());
                [p[0].to_bits(), p[1].to_bits()]
            })
            .collect()
    }

    fn set_curve(s: &mut System<TestApp>, g: Id<GNode>, points: &[[u64; 2]; 4]) {
        for (cp, p) in s.spline_mut(g).curve.points.iter_mut().zip(points) {
            *cp = [f64::from_bits(p[0]), f64::from_bits(p[1]), 1.0];
        }
    }

    #[test]
    fn compute_vector_of_a_dependence_reads_the_point_with_the_transform_of_the_state() {
        let (mut s, g) = processed();
        s.spline_mut(g).conditions[2].vector = [9.0, 9.0];
        let c = s.spline(g).conditions[2];
        let point = c.g_node.expect("a G_COI condition");
        let position = s.control_point_position(point);
        // The state 0: `compute_vector` reads the point, and `vector` reads the saved vector.
        s.globals.apply_state = ApplyState(0);
        assert_eq!(s.interp_vector(&c, true), position);
        assert_eq!(s.interp_vector(&c, false), [9.0, 9.0]);
        // The state 5: the two forms apply the transform of the point.
        s.globals.apply_state = ApplyState(5);
        s.geometry_mut(point).slots.slots[2] = translation(0.5, 0.25);
        let moved = [position[0] + 0.5, position[1] + 0.25];
        assert_eq!(s.interp_vector(&c, true), moved);
        assert_eq!(s.interp_vector(&c, false), moved);
    }

    #[test]
    #[should_panic(expected = "compute_vector (0x620080) of a condition of the type 2 with a DEPENDENCE")]
    fn compute_vector_of_a_derivative_with_a_dependence_stops() {
        let (mut s, g) = processed();
        s.spline_mut(g).conditions[1].kind = 2;
        let c = s.spline(g).conditions[1];
        let _ = s.interp_vector(&c, true);
    }

    #[test]
    fn the_new_parameterisation_gives_the_chord_lengths_of_the_present_points() {
        let (mut s, g) = processed();
        let original: Vec<u64> = s.spline(g).conditions.iter().map(|c| c.parameter.to_bits()).collect();
        // The points of the add give the parameters of the add again (the state 4 of `x2_comsol_spline`).
        s.spline_mut(g).conditions[1].parameter = 0.5;
        assert!(s.new_parameterisation(g));
        let params: Vec<u64> = s.spline(g).conditions.iter().map(|c| c.parameter.to_bits()).collect();
        assert_eq!(params, original);
        assert_eq!(original[1], 0x3fd6_82a1_974b_8017);
        // A moved point gives the chord lengths of the moved points, and the parameters of the add stay in +96.
        let point = s.spline(g).conditions[1].g_node.expect("a G_COI condition");
        s.globals.apply_state = ApplyState(5);
        s.geometry_mut(point).slots.slots[2] = translation(0.0, 0.5);
        assert!(s.new_parameterisation(g));
        let spline = s.spline(g);
        let points: Vec<[f64; 2]> = spline.conditions.iter().map(|c| s.interp_vector(c, true)).collect();
        let originals: Vec<f64> = spline.conditions.iter().map(|c| c.original_parameter).collect();
        let accuracy = spline.limits.accuracy(s.globals.resolutions.relative);
        let (ok, expected) = chord_length_parameters(&points, &originals, &[0, 1, 2, 3], accuracy, false);
        assert!(ok);
        let params: Vec<f64> = spline.conditions.iter().map(|c| c.parameter).collect();
        assert_eq!(params, expected);
        assert_ne!(params[1].to_bits(), original[1]);
        assert_eq!(originals.iter().map(|t| t.to_bits()).collect::<Vec<_>>(), original);
        assert_eq!(spline.curve.knots, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
    }

    #[test]
    fn the_parameterisation_0_keeps_the_parameters() {
        let (mut s, g) = processed();
        s.spline_mut(g).parameterisation = 0;
        s.spline_mut(g).conditions[1].parameter = 0.5;
        assert!(s.new_parameterisation(g));
        assert_eq!(s.spline(g).conditions[1].parameter, 0.5);
    }

    #[test]
    #[should_panic(expected = "new_parameterisation<DCM2_Centripetal_vec2> (0x9a7910)")]
    fn the_centripetal_parameterisation_stops() {
        let (mut s, g) = processed();
        s.spline_mut(g).parameterisation = CENTRIPETAL;
        let _ = s.new_parameterisation(g);
    }

    #[test]
    #[should_panic(expected = "the application callout of new_parameterisation (0x99b0d8) for the parameterisation 1")]
    fn the_uniform_parameterisation_stops_at_the_callout() {
        let (mut s, g) = processed();
        s.spline_mut(g).parameterisation = 1;
        let _ = s.new_parameterisation(g);
    }

    #[test]
    fn the_shape_change_of_the_state_4_solves_the_conditions_from_the_points_of_the_state_5() {
        // The second call of `apply_shape_change` (0x99b250) in the first `re_evaluate` of `x2_comsol_spline`: the
        // curve holds the points of the state 5, and the identity transforms give the points of the conditions.
        let (mut s, g) = processed();
        s.globals.apply_state = ApplyState(4);
        set_curve(&mut s, g, &STATE_5);
        assert!(s.apply_shape_change(g, true, 0, true, false));
        assert_eq!(curve_bits(&s, g), STATE_4);
    }

    #[test]
    fn the_external_shape_change_writes_the_solved_points_and_a1_skips_the_solve() {
        // The tidy up of the first `re_evaluate` of `x2_comsol_spline`: the solve from the points of the state 4
        // gives the same bits.
        let (mut s, g) = processed();
        s.globals.apply_state = ApplyState(4);
        set_curve(&mut s, g, &STATE_4);
        assert!(s.apply_external_shape_change(g, false, true));
        assert_eq!(curve_bits(&s, g), STATE_4);
        set_curve(&mut s, g, &STATE_5);
        assert!(s.apply_external_shape_change(g, true, false));
        assert_eq!(curve_bits(&s, g), STATE_5);
    }

    #[test]
    fn the_save_of_the_vectors_reads_the_points_of_the_conditions() {
        let (mut s, g) = processed();
        for c in &mut s.spline_mut(g).conditions {
            c.vector = [9.0, 9.0];
        }
        s.save_interp_vectors(g);
        let spline = s.spline(g);
        for c in &spline.conditions {
            let point = c.g_node.expect("a G_COI condition");
            assert_eq!(c.vector, s.control_point_position(point));
        }
    }

    /// The fast solver of four `G_COI` conditions at four parameters keeps the curve through the points: the band
    /// of the cubic Bezier is (3, 3), and each residual is not more than the linear resolution.
    #[test]
    fn the_shape_change_with_the_fast_solver_solves() {
        let (mut s, g) = processed();
        assert!(s.spline(g).fast_solver.is_some());
        assert!(s.apply_shape_change(g, true, 0, true, true));
        let solver = s.spline(g).fast_solver.as_ref().expect("a fast solver");
        assert_eq!((solver.band, solver.matrix_rows), ((3, 3), 4));
    }

    #[test]
    fn the_points_of_the_conditions_are_interpolation_points_and_get_the_incremental_mark() {
        use crate::system::drag_compute::G_INCREMENTAL;
        let (mut s, g) = processed();
        let points: Vec<_> = s.spline(g).conditions.iter().filter_map(|c| c.g_node).collect();
        assert!(points.iter().all(|&point| s.is_an_interpolation_point(g, point)));
        assert!(!s.is_an_interpolation_point(g, g));
        s.mark_interpolation_points_incremental(g);
        assert!(points.iter().all(|&point| s.g_nodes[point].flags & G_INCREMENTAL != 0));
        assert_eq!(s.g_nodes[g].flags & G_INCREMENTAL, 0);
    }

    #[test]
    fn the_incremental_mark_of_a_spline_marks_the_resolved_list() {
        use crate::system::drag_compute::G_INCREMENTAL;
        let (mut s, g) = processed();
        let p = s.partition_of(g);
        let points: Vec<_> = s.spline(g).conditions.iter().filter_map(|c| c.g_node).collect();
        let resolved = s.partitions[p].resolved;
        for &point in &points[1..] {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, point, Some(resolved), None);
        }
        s.mark_incremental(g);
        assert_ne!(s.g_nodes[g].flags & G_INCREMENTAL, 0);
        assert_eq!(s.g_nodes[points[0]].flags & G_INCREMENTAL, 0);
        assert!(
            points[1..]
                .iter()
                .all(|&point| s.g_nodes[point].flags & G_INCREMENTAL != 0)
        );
    }

    #[test]
    fn the_defining_dependees_of_an_interp_spline_are_the_points_of_the_conditions() {
        let (s, g) = processed();
        let points: Vec<_> = s.spline(g).conditions.iter().filter_map(|c| c.g_node).collect();
        let mut dependees = s.stack_all_defining_dependees(g);
        dependees.sort_unstable();
        let mut expected = points;
        expected.sort_unstable();
        assert_eq!(dependees, expected);
    }

    #[test]
    fn a_condition_that_is_not_g_coi_asks_for_an_update() {
        let mut c = conditions(&points([0.0, 0.0]), &[0.0, 0.35, 0.65, 1.0]);
        assert_eq!(interp_conditions_update(&c), 0);
        assert_eq!(interp_conditions_update(&[]), 0);
        c[2].kind = COI;
        assert_eq!(interp_conditions_update(&c), 0x1_0000);
    }

    #[test]
    fn the_classes_and_the_balance_of_the_freedoms() {
        let (_, nodes) = system();
        let shared = [None, nodes[0], None, nodes[0], nodes[1]];
        let args = ClassArgs {
            mask: 0,
            order: 4,
            periodic: false,
            linear_resolution: 1.0e-6,
        };
        let points = [[0.0, 0.0]; 5];
        assert_eq!(equivalence_classes(&args, &shared, &points, |g| g), [0, 1, 2, 1, 3]);
        // A periodic spline with no CP_N repeats the classes of its first n − order + 1 control points.
        let periodic = ClassArgs { periodic: true, ..args };
        let free = [None; 7];
        assert_eq!(
            equivalence_classes(&periodic, &free, &[[0.0, 0.0]; 7], |g| g),
            [0, 1, 2, 3, 0, 1, 2]
        );
        // With CP_N and CP_VECTORS: the last control points must repeat the first ones within the tolerance.
        let vectors = ClassArgs {
            mask: CP_N | CP_VECTORS,
            ..periodic
        };
        let ring = [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.0, 1.0],
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
        ];
        assert_eq!(
            equivalence_classes(&vectors, &free, &ring, |g| g),
            [0, 1, 2, 3, 0, 1, 2]
        );
        let mut open = ring;
        open[6] = [2.0, 2.0];
        assert_eq!(
            equivalence_classes(&vectors, &free, &open, |g| g),
            [0, 1, 2, 3, 4, 5, 6]
        );
        let coi = |kind| SolverCondition {
            kind,
            parameter: 0.0,
            vector: [0.0, 0.0],
            weight: 1.0,
            skip: false,
        };
        // Three free classes give 6 freedoms. The fixed first point of the class 0 counts with its second point.
        let conditions = [coi(G_COI), coi(4), coi(COI), coi(9)];
        assert_eq!(
            remove_interpolation_conditions(&[1, 0, 0, 0], &[0, 0, 1, 2], &conditions),
            1
        );
        assert_eq!(
            remove_interpolation_conditions(&[1, 1, 0, 1], &[0, 0, 1, 2], &conditions),
            -3
        );
    }

    #[test]
    fn the_solve_of_the_add_writes_the_status_of_each_condition() {
        let (mut s, nodes) = system();
        let params = [0.0, 0.351_723_096_608_112_85, 0.644_706_018_983_531_7, 1.0];
        let g = s
            .add_spline_g(AppPtr::from_addr(10), &interpolating(&nodes, &params, &[G_COI; 4]))
            .node
            .expect("a spline");
        let set = |s: &mut System<TestApp>, status| {
            for c in &mut s.spline_mut(g).conditions {
                c.status = status;
            }
        };
        set(&mut s, 7);
        let knots = s.spline(g).curve.knots.clone();
        let mut points: Vec<[f64; 2]> = POINTS.iter().map(|p| p.map(f64::from_bits)).collect();
        let result = s.solve_interp_conditions(g, false, 4, &knots, &[1.0; 4], &mut points, false, false);
        assert_eq!(result, spline_solver::SOLVED);
        assert!(s.spline(g).conditions.iter().all(|c| c.status == 0));
        // With `compute`, the statuses do not change.
        set(&mut s, 7);
        let _ = s.solve_interp_conditions(g, false, 4, &knots, &[1.0; 4], &mut points, true, false);
        assert!(s.spline(g).conditions.iter().all(|c| c.status == 7));
    }

    #[test]
    #[should_panic(expected = "the removal of the interpolation conditions (0x2cbf00) with the balance -2")]
    fn fewer_freedoms_than_the_conditions_stop() {
        let (mut s, nodes) = system();
        let params = [0.0, 0.351_723_096_608_112_85, 0.644_706_018_983_531_7, 1.0];
        let g = s
            .add_spline_g(AppPtr::from_addr(10), &interpolating(&nodes, &params, &[G_COI; 4]))
            .node
            .expect("a spline");
        let knots = s.spline(g).curve.knots.clone();
        let _ = s.solve_interp_conditions(g, false, 4, &knots[1..], &[1.0; 3], &mut [[0.0; 2]; 3], false, false);
    }

    #[test]
    fn only_the_g_coi_nodes_merge_their_partitions() {
        let (mut s, nodes) = system();
        let params = [0.0, 0.35, 0.65, 1.0];
        // The points of `add_g` are in one partition. Thus the test reads the target, and not a merge of two lists.
        let mut target = None;
        s.merge_interp_partitions(&interpolating(&nodes, &params, &[COI; 4]), &mut target);
        assert_eq!(target, None);
        s.merge_interp_partitions(&interpolating(&nodes, &params, &[COI, G_COI, COI, COI]), &mut target);
        assert_eq!(target, Some(s.partition_of(nodes[1].expect("a point"))));
    }

    #[test]
    #[should_panic(expected = "the interpolation v nodes of DCM_add_spline_g (0x68c7b0)")]
    fn a_v_node_that_is_not_null_stops() {
        let (mut s, nodes) = system();
        let params = [0.0, 0.35, 0.65, 1.0];
        let v_nodes = [false, false, true, false, false, false, false, false];
        let base = interpolating(&nodes, &params, &[G_COI; 4]);
        let data = SplineInput {
            interp: InterpInput {
                v_nodes: &v_nodes,
                ..base.interp
            },
            ..base
        };
        let _ = s.add_spline_g(AppPtr::from_addr(10), &data);
    }

    #[test]
    fn bad_interpolation_data_gives_the_bits_of_the_original() {
        let (mut s, nodes) = system();
        let params = [0.0, 0.35, 0.65, 1.0];
        let no_params = SplineInput {
            given: interpolating(&nodes, &params, &[G_COI; 4]).given & !INTERP_PARAMETERS,
            parameterisation: 1,
            ..interpolating(&nodes, &params, &[G_COI; 4])
        };
        let added = s.add_spline_g(AppPtr::from_addr(10), &no_params);
        assert_eq!((added.node, added.bad_mask), (None, INTERP_PARAMETERS));
        let three = [Some(nodes[0].expect("a point")), nodes[1], nodes[2]];
        let added = s.add_spline_g(AppPtr::from_addr(10), &interpolating(&three, &params[..3], &[G_COI; 3]));
        assert_eq!((added.node, added.bad_mask), (None, INTERP_N));
        let null = [None, nodes[1], nodes[2], nodes[3]];
        let added = s.add_spline_g(AppPtr::from_addr(10), &interpolating(&null, &params, &[G_COI; 4]));
        assert_eq!((added.node, added.bad_mask), (None, INTERP_G_NODES));
        let down = [0.0, 0.65, 0.35, 1.0];
        let added = s.add_spline_g(AppPtr::from_addr(10), &interpolating(&nodes, &down, &[G_COI; 4]));
        assert_eq!((added.node, added.bad_mask), (None, INTERP_PARAMETERS));
        assert!(s.app.take_log().is_empty());
    }
}
