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
const COI: i32 = 0;
/// `DCM_BS_ITYPE_G_COI`
pub(crate) const G_COI: i32 = 1;
/// `DCM_BS_IDURATION_ALWAYS`
const ALWAYS: i32 = 1;

/// `DCM2_idim_sys_manager::splines_450` (manager globals byte +249). Only the backdoor call `DCM2_set_splines_450`
/// (0x2ae680) sets it, and the port has no such call. `gdb` measured 0 in `x2_comsol_spline`.
pub(crate) const SPLINES_450: bool = false;

/// One interpolation condition: the fields of a `DCM2_ic_node` (0xe8 bytes, vtable 0xDE2DA8) that the port reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct InterpCondition {
    /// The index of the condition in the data (+56)
    pub index: i32,
    /// The `DCM_bs_itype` (+64)
    pub kind: i32,
    /// The parameter on the spline (+72)
    pub parameter: f64,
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
    /// The two dwords +204 and +208: [`Self::initialise`] copies +212 into them in the PGM solve iteration 1. The
    /// constructor writes 0
    pub previous_statuses: [i32; 2],
    /// The dword +212: [`Self::initialise`] writes 0. The constructor writes 0
    pub solve_status: i32,
    /// The byte +216: [`Self::initialise`] sets it if the last command of the partition (+2800) is 9. The constructor
    /// writes 0
    pub last_command_9: bool,
}

impl InterpCondition {
    /// The data of a new condition in `update_interpolation_conditions` (0x98e670): `DCM2_interp_data(kind, 0.0, (0,
    /// 0), null, null, null, 1.0, ALWAYS)` (0x625b40).
    pub(crate) const fn new(index: i32, kind: i32) -> Self {
        Self {
            index,
            kind,
            parameter: 0.0,
            vector: [0.0, 0.0],
            g_node: None,
            weight: 1.0,
            duration: ALWAYS,
            status: 0,
            dependence: None,
            coincidence: None,
            previous_statuses: [0, 0],
            solve_status: 0,
            last_command_9: false,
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
    /// needs the dependence `INTERP` and the types. Then the groups of equal parameters, [`Self::check_interp_data`],
    /// and the scale direction of a scalable spline.
    ///
    /// # Panics
    ///
    /// For the branches that the measured scenarios do not reach (task B.3): a condition of a type more than 1 with the
    /// parameterisation 2 thru 4, no parameters, and the types 4, 5, and 6 in the groups of equal parameters.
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
            if m & DEPENDENCE == 0 || data.dependence != 1 {
                *bad = DEPENDENCE | PARAMETERISATION;
                return false;
            }
            if !typed {
                *bad = INTERP_TYPES | PARAMETERISATION;
                return false;
            }
            assert!(
                parameters,
                "is_spline (0x99a040) of a parameterisation rule with no parameters comes with task B.3"
            );
            assert!(
                data.interp.types.iter().all(|&kind| kind <= G_COI),
                "is_spline (0x99a040) of the parameterisation rules with the condition types 2 thru 6 comes with task \
                 B.3"
            );
            !SPLINES_450
        } else {
            nodes_or_vectors != 0 && !SPLINES_450 && typed
        };
        if groups && parameters && !self.interp_groups_ok(data, bad) {
            return false;
        }
        if !self.check_interp_data(data, bad) {
            return false;
        }
        if m & SCALE_DIRECTION == 0 && matches!(data.rigidity, 2 | 4) {
            *bad |= SCALE_DIRECTION;
            return false;
        }
        true
    }

    /// The groups of equal parameters in `is_spline` (0x99a040, the decompiled lines 504 thru 580). A group holds the
    /// next conditions with a parameter in t ± `maxsd(tol, |t| tol)`, with the parameter t of the first condition of
    /// the group and the tolerance of the manager globals +104. A parameter less than the group gives
    /// `INTERP_PARAMETERS`, and so do two `COI` conditions at one parameter. O(n) in the conditions.
    ///
    /// # Panics
    ///
    /// For the types `CURVATURE`, `DERIV1_DIR`, and `DERIV1_LEN` (4, 5, and 6) in a group: task B.3.
    fn interp_groups_ok(&self, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let tol = self.globals.resolutions.relative;
        let params = data.interp.parameters;
        let mut coi: Option<f64> = None;
        let mut i = 0;
        while i < params.len() {
            let t = params[i];
            let band = maxsd(tol, t.abs() * tol);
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
                let kind = data.interp.types[j];
                assert!(
                    !matches!(kind, 4..=6),
                    "the condition types 4, 5, and 6 in the groups of is_spline (0x99a040) come with task B.3"
                );
                if kind == COI {
                    if coi.is_some_and(|c| band > (c - t).abs()) {
                        *bad |= INTERP_PARAMETERS;
                        return false;
                    }
                    coi = Some(t);
                }
                j += 1;
            }
            i = j;
        }
        true
    }

    /// `check_data(true, periodic, degree, 0, interp_n, data, tol, null)` (0x989e40) of the interpolation form. O(n)
    /// in the conditions.
    ///
    /// The degree must be positive (else `DEGREE`). The freedoms of the conditions (2 for the types 0 thru 4, 1 for 5
    /// and 6, refer to the decompiled line 127) must be at least 2 degree + 2, or 4 for a periodic spline (else
    /// `INTERP_N`). Each `G_COI` g node must not be null and must be a point (else `INTERP_G_NODES`). The parameters must
    /// not decrease by more than (|t| + 1) tol (else `INTERP_PARAMETERS`).
    ///
    /// Data with no types counts 2 freedoms for each condition: the node data (`a8`) of the add is null.
    ///
    /// # Panics
    ///
    /// For a periodic spline: its parameters have one more value (task B.3).
    fn check_interp_data(&self, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let m = data.mask;
        if data.degree <= 0 {
            *bad |= DEGREE;
            return false;
        }
        assert!(
            data.periodicity != 1,
            "check_data (0x989e40) of a periodic interpolating spline comes with task B.3"
        );
        let need = 2 * data.degree + 2;
        if data.interp_n <= 0 {
            *bad |= INTERP_N;
            return false;
        }
        let typed = m & INTERP_TYPES != 0;
        let n = usize::try_from(data.interp_n).unwrap_or(0);
        let freedoms: i32 = (0..n)
            .map(|i| {
                let kind = if typed { data.interp.types[i] } else { COI };
                if kind <= 4 { 2 } else { i32::from(kind - 5 < 2) }
            })
            .sum();
        if freedoms < need {
            *bad |= INTERP_N;
            return false;
        }
        if m & INTERP_G_NODES != 0 && typed {
            let bad_node = data.interp.types.iter().zip(data.interp.g_nodes).any(|(&kind, g)| {
                kind == G_COI && g.is_none_or(|g| self.geometry(g).kind != crate::model::kinds::GeometryKind::POINT)
            });
            if bad_node {
                *bad |= INTERP_G_NODES;
                return false;
            }
        }
        if m & INTERP_PARAMETERS != 0 {
            let tol = self.globals.resolutions.relative;
            if data
                .interp
                .parameters
                .windows(2)
                .any(|w| w[0] > (w[1].abs() + 1.0) * tol + w[1])
            {
                *bad |= INTERP_PARAMETERS;
                return false;
            }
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
    /// 5. The knots ([`interpolating_knots`]), and n − order control point infos.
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
    /// measured add does not reach (task B.3): a periodic or rational spline, `CP_FREEDOMS`, `CP_WEIGHTS`, no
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
        let periodic = m & PERIODICITY != 0 && data.periodicity == 1;
        assert!(
            !periodic,
            "update_spline (0x99c9f0) of a periodic interpolating spline comes with task B.3"
        );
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
                let (ok, values) = self.chord_length_parameterisation(data, accuracy);
                assert!(
                    m & INTERP_G_NODES != 0 || ok,
                    "the BAD_DATA of a failed parameterisation in update_spline (0x99c9f0) comes with task B.3"
                );
                params = values;
            }
        }
        assert!(
            spline.dependence == 1,
            "the control points of an interpolating spline with the dependence CP (0x99c9f0) come with task B.3"
        );
        spline.conditions = interp_conditions(data, &params);
        let knots = interpolating_knots(&spline.conditions, order, tol);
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
        let mut points = initial_control_points(&spline.conditions, &knots, order, n, tol);
        spline.mask |= m;
        let weights = vec![1.0; n];
        let result = self.solve_interp_conditions(g, order, &knots, &weights, &mut points, false, false);
        assert!(
            result == spline_solver::SOLVED,
            "the result {result} of solve_interp_conditions (0x990e80) in update_spline (0x99c9f0) comes with task B.3"
        );
        self.spline_mut(g)
            .update_spline_geometry(order - 1, knots, &points, &weights, true);
    }

    /// `DCM2_spline_g_node_data::solve_interp_conditions(periodic, order, n, m, knots, weights, points, compute,
    /// linear)` (0x990e80) of a spline that is not periodic. Return the result of the solve. O(s m n²) for s Newton
    /// steps, m conditions, and n control points.
    ///
    /// 1. No condition gives [`spline_solver::SOLVED`].
    /// 2. The data of the solver for each condition, in the sequence of the indices (`ic_node(j)`, 0x9897b0): the
    ///    type, the parameter, the weight, and [`Self::interp_vector`] (`compute` = `compute_vector`, 0x620080, which
    ///    gives the same vector with no interpolation variable).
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
    /// For the branches that the measured scenarios do not reach (task B.3): a periodic spline, the dependence `CP`, a
    /// negative balance of the freedoms (the removal of the conditions), and the types `DERIV1_DIR` and `DERIV1_LEN`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn solve_interp_conditions(
        &mut self,
        g: Id<GNode>,
        order: usize,
        knots: &[f64],
        weights: &[f64],
        points: &mut [[f64; 2]],
        compute: bool,
        linear: bool,
    ) -> u32 {
        let spline = self.spline(g);
        let m = spline.conditions.len();
        if m == 0 {
            return spline_solver::SOLVED;
        }
        assert!(
            !spline.periodic,
            "solve_interp_conditions (0x990e80) of a periodic spline comes with task B.3"
        );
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
                    vector: self.interp_vector(c),
                    weight: c.weight,
                    skip: false,
                }
            })
            .collect();
        let freedoms = vec![0; points.len()];
        let classes = equivalence_classes(&spline.control_nodes);
        let balance = remove_interpolation_conditions(&freedoms, &classes, &conditions);
        assert!(
            balance >= 0,
            "the removal of the interpolation conditions (0x2cbf00) with the balance {balance} comes with task B.3"
        );
        let input = SolveInput {
            periodic: false,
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

    /// `DCM2_ic_node::vector()` (0x620000): the vector of the condition, or with a g node and an apply-transforms
    /// state that is not 0, slot 50 (`value(1)`) of the g node: the cached position with the transform. O(1).
    ///
    /// # Panics
    ///
    /// For a condition with a DEPENDENCE (+152) in that case: the original reads the g node of its other bond (task
    /// B.3).
    fn interp_vector(&self, c: &InterpCondition) -> [f64; 2] {
        assert!(
            c.dependence.is_none(),
            "DCM2_ic_node::vector (0x620000) and compute_vector (0x620080) of a condition with a DEPENDENCE come with \
             task B.3"
        );
        match c.g_node {
            Some(ic) if self.globals.apply_state.0 != 0 => {
                let [x, y] = self.control_point_position(ic);
                let p = self.transformed_position(ic, d3u::geom::Vec2::new(x, y));
                [p.x, p.y]
            }
            _ => c.vector,
        }
    }

    /// `calculate_new_parameterisation<DCM2_Chord_length_vec2>(data, out)` (0x9a5a50): the types of the data, the point
    /// of each condition (the cached position of a `G_COI` g node, slot 50, or the vector of a `COI`), the parameters of
    /// the data, and the indices of the `COI` and `G_COI` conditions. Then [`chord_length_parameters`] with the
    /// parametric accuracy `accuracy` of the spline (slot 187). O(n) in the conditions.
    fn chord_length_parameterisation(&self, data: &SplineInput<'_>, accuracy: f64) -> (bool, Vec<f64>) {
        let n = usize::try_from(data.interp_n).unwrap_or(0);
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
        chord_length_parameters(&points, data.interp.parameters, &indices, accuracy)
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

/// `assign_equivalence_classes(mask, n, order, periodic, infos, points, out, tol)` (0x9883d0) of a spline that is not
/// periodic: each control point with no g node gets a new class, and the control points of one g node share its
/// class. The classes are in the sequence of the first occurrence. O(n²) in the control points.
#[must_use]
pub fn equivalence_classes(nodes: &[Option<Id<GNode>>]) -> Vec<usize> {
    let mut classes = Vec::with_capacity(nodes.len());
    let mut next = 0;
    for (i, node) in nodes.iter().enumerate() {
        let earlier = node.and_then(|g| (0..i).find(|&j| nodes[j] == Some(g)));
        classes.push(earlier.map_or_else(
            || {
                next += 1;
                next - 1
            },
            |j| classes[j],
        ));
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
        if m & INTERP_VECTORS != 0 && condition.kind != G_COI {
            condition.vector = data.interp.vectors[i];
        }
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

/// `DCM2_spline_g_node_data::calculate_parameters<DCM2_Chord_length_vec2>(types, points, params, indices, false, out)`
/// (0x9a4e80) with the parameters of the data and no period. Return the result and the new parameters. O(n) in the
/// conditions.
///
/// The cumulative chord length c of each point of `indices` (`D3U_vec2::length` of the difference of two points)
/// maps to t0 + c (t1 − t0) / L, with the first and last parameters t0 and t1 of `indices` and the total length L,
/// limited by `minsd(maxsd(t0, t), t1)`. The map stops at the first point at the total length (|c − L| < `accuracy`),
/// and each later parameter is t1. The parameters before the first index are t0. A total length less than `accuracy`
/// gives `false` and the parameters of the data.
///
/// # Panics
///
/// For the branches that the measured adds do not reach (task B.3): fewer than two conditions, no parameters, a
/// condition between two indices, a decreasing parameter, and a condition after the last index.
#[must_use]
pub fn chord_length_parameters(
    points: &[[f64; 2]],
    params: &[f64],
    indices: &[usize],
    accuracy: f64,
) -> (bool, Vec<f64>) {
    let n = points.len();
    assert!(
        n > 1 && !params.is_empty() && !indices.is_empty(),
        "calculate_parameters (0x9a4e80) with fewer than two conditions or no parameters comes with task B.3"
    );
    let mut out = vec![0.0; n];
    let k0 = indices[0];
    let first = params[k0];
    let mut last = first;
    let mut at = k0;
    let mut prev = points[k0];
    let mut prev_index = k0;
    for &i in &indices[1..] {
        let [x, y] = points[i];
        let d = d3u::geom::Vec2::new(x - prev[0], y - prev[1]).length();
        let sum = out[at] + d;
        assert!(
            params[i] - last >= 0.0,
            "calculate_parameters (0x9a4e80) with a decreasing parameter comes with task B.3"
        );
        assert!(
            prev_index + 1 == i,
            "calculate_parameters (0x9a4e80) with a condition between two chord points comes with task B.3"
        );
        out[at + 1] = sum;
        at += 1;
        prev = points[i];
        prev_index = i;
        last = params[i];
    }
    assert!(
        n <= prev_index + 1,
        "calculate_parameters (0x9a4e80) with a condition after the last chord point comes with task B.3"
    );
    let total = out[at];
    let length = total - out[0];
    if !jbe(accuracy, length) {
        return (false, params.to_vec());
    }
    let scale = (last - first) / length;
    for value in &mut out[..=k0] {
        *value = first;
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

/// `DCM2_spline_g_node_data::find_interpolating_knot_vector(false, order, knots)` (0x98a7f0) for a spline that is
/// not periodic. Return the knots. O(n²) in the conditions.
///
/// 1. The distinct parameters: a group holds the next conditions in the list with a parameter of t + (|t| + 1) tol or
///    less, with the parameter t of the first condition of the group and the tolerance of the manager globals +104.
///    A pass for the freedoms 2, then a pass for the freedoms 1 ([`n_dof`]), add t one time for each 2 freedoms of the
///    pass, and one time for a remainder of 1.
/// 2. The first `order` knots are the first distinct parameter. Each knot at an index of the number of distinct
///    parameters or more is the last distinct parameter.
///
/// # Panics
///
/// For more distinct parameters than `order`: the averaged knots between the ends come with task B.3.
#[must_use]
pub fn interpolating_knots(conditions: &[InterpCondition], order: usize, tol: f64) -> Vec<f64> {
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
    let count = distinct.len() + order;
    assert!(
        distinct.len() <= order,
        "the averaged knots of find_interpolating_knot_vector (0x98a7f0) come with task B.3"
    );
    let mut knots = vec![0.0; count];
    let ends = order.min(count);
    for knot in &mut knots[..ends] {
        *knot = distinct[0];
    }
    for knot in &mut knots[ends..] {
        *knot = distinct[distinct.len() - 1];
    }
    knots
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
    let (lo, hi) = (params[0], params[count - 1]);
    let divisor = f64::from(u32::try_from(order - 1).unwrap_or(u32::MAX));
    (0..n)
        .map(|i| {
            let mut s = 0.0;
            for knot in &knots[i + 1..i + order] {
                s += knot;
            }
            s /= divisor;
            let (mut a, mut b) = (0, count - 1);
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
    use crate::system::spline::InterpInput;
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
        let (ok, params) = chord_length_parameters(&first, &data, &[0, 1, 2, 3], accuracy);
        assert!(ok);
        assert_eq!(
            bits(&params),
            [0, 0x3fd6_82a1_974b_8017, 0x3fe4_a16e_8462_322b, 0x3ff0_0000_0000_0000]
        );
        let origin = points([0.0, 0.0]);
        let data = [0.0, 0.354_029_781_589_297_54, 0.645_970_218_410_702_5, 1.0];
        let (ok, params) = chord_length_parameters(&origin, &data, &[0, 1, 2, 3], accuracy);
        assert!(ok);
        assert_eq!(
            bits(&params),
            [0, 0x3fd6_a86c_876f_1b8b, 0x3fe4_abc9_bc48_723b, 0x3ff0_0000_0000_0000]
        );
    }

    #[test]
    fn points_at_one_position_keep_the_parameters_of_the_data() {
        let same = vec![[1.0, 2.0]; 3];
        let (ok, params) = chord_length_parameters(&same, &[0.0, 0.5, 1.0], &[0, 1, 2], 1.0e-15);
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
    #[should_panic(expected = "the averaged knots of find_interpolating_knot_vector (0x98a7f0)")]
    fn more_distinct_parameters_than_the_order_stop() {
        let c = conditions(&points([0.0, 0.0]), &[0.0, 0.35, 0.65, 1.0]);
        let _ = interpolating_knots(&c, 3, TOL);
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
        let first: Vec<[u64; 2]> = initial_control_points(&c, &knots, 4, 4, TOL)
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
        let first: Vec<[u64; 2]> = initial_control_points(&c, &knots, 4, 4, TOL)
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

    #[test]
    #[should_panic(expected = "process_interp_dependent (0x627ab0) of a condition of the type 0")]
    fn a_coi_condition_in_the_process_stops() {
        let (mut s, g, p) = added();
        s.partitions[p].global_data.count_geometry(GeometryKind::SPLINE);
        s.spline_mut(g).conditions[1].kind = COI;
        s.process_spline_g_nodes(p);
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

    #[test]
    #[should_panic(
        expected = "DCM2_ic_node::vector (0x620000) and compute_vector (0x620080) of a condition with a DEPENDENCE"
    )]
    fn the_vector_of_a_condition_with_a_dependence_stops() {
        let (mut s, g, _) = added();
        let h = s.bonds.next_id();
        s.spline_mut(g).conditions[2].dependence = Some(h);
        let c = s.spline(g).conditions[2];
        let _ = s.interp_vector(&c);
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
        assert_eq!(equivalence_classes(&shared), [0, 1, 2, 1, 3]);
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
        let result = s.solve_interp_conditions(g, 4, &knots, &[1.0; 4], &mut points, false, false);
        assert_eq!(result, spline_solver::SOLVED);
        assert!(s.spline(g).conditions.iter().all(|c| c.status == 0));
        // With `compute`, the statuses do not change.
        set(&mut s, 7);
        let _ = s.solve_interp_conditions(g, 4, &knots, &[1.0; 4], &mut points, true, false);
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
        let _ = s.solve_interp_conditions(g, 4, &knots[1..], &[1.0; 3], &mut [[0.0; 2]; 3], false, false);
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
