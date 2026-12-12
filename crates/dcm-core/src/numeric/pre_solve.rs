//! `DCM2_subdiagram_pre_solve` (64 bytes): the pre-solve of the trial path of `DCM2_subdiagram::resolvable`
//! (0xaca400).
//!
//! The probe `the_original_pre_solve_steps` of `dcm-oracle` measures the steps of `full_pre_solve` (0x871240) in the
//! two numeric scenarios. `solve_external_equal_dists` changes nothing. `jiggle_dimension_values` (0x86dc80) changes
//! the three dimension values 3.0, 2.0, and 0.5 by a small amount. The pre-solve cases 1 to 5 give 0 and change
//! nothing. `solve_constraints(0, true)` gives 1 and moves the two members. `matrix_rank` then gives the estimate of
//! `resolvable`.

use core::f64::consts::TAU;

use d3u::maths;
use dcm_frustum::app::Application;

use super::cache::{RESTORE_DETAIL_1, StateCache, a_dimension};
use super::process::MatrixRow;
use super::solve::RowRef;
use super::subdiagram::Subdiagram;
use crate::measure::residual::{d_node_angle, dm_measured_value, r_node_an_angle};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{DNode, GNode, RNode, VNode};

mod case_5;

pub use case_5::{ArcLengthEquation, Case5Configuration};

/// `FSOLVE_ALL_OVER_RIGID`: the option of `solve_over_rigid_sets_not_as_pre_v48` (0x68ba40)
const SOLVE_ALL_OVER_RIGID: i32 = 10170;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`): with the option on and no object at partition +3280, the mode is 2.
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// The geometry type 17 (a circular pattern): `DCM2_r_node::an_angle` (0x93e9f0) of the type 27 reads it.
const CIRCULAR_PATTERN: i32 = 17;

/// The measured value that the port gives for a CURVE_LENGTH r node (the type 25) in slot 92
/// (`DCM2_r_node::measured_value`, 0x93e1f0, [`System::removed_measured_value`]).
///
/// The switch of the original on the type (+236) has no case 25: the default case gives 1 and does not write the
/// value. Thus the callers read a local that an earlier frame left: 0.0, a double of an earlier call, or a heap or stack
/// pointer (a subnormal near 4.6e-310 or 6.95e-310). This is an undefined behaviour of the original, and the pointers
/// change with the heap state. The port gives NaN, a defined value that fails each compare of the callers (`comisd`
/// with `ja`):
///
/// - `presolve_without_dimensions` (0x870d70, the call at 0x871146): `linear > |m|` is false, and the walk goes on
/// - `DCM2_scalable_search::r_hit` (0x26be10, the call at 0x26be9e): `tolerance > |m|` is false, and the search stays
///   valid.
///
/// Measured with `gdb` (C.1pd, profile matrix, 13 seeds): in the seeds 216, 2439, 3636, 4276, and 4329 no read changes
/// a decision, and NaN gives the result of the original. In the seeds 804, 1174, 1482, 1596, 2089, 2197, 4319, and
/// 4918 the unwritten value (a heap pointer, or a stale 0.0) changes a decision of the original: `r_hit` makes the
/// search not valid, or the pre-solve fails. No defined value gives these results. With NaN, the 13 sessions go to
/// later named stops (task C.1ph), thus no session differs from the original, and `ORIGINAL_UB` of `dcm-oracle` has no
/// row for them. A session whose first difference comes from that decision gets a row there. Slot 107 of an r node
/// (`DCM2_r_node::satisfied`, 0x93fc50) keeps its own emulation of the local, `CURVE_LENGTH_MEASURE` of the satisfied
/// module.
pub const CURVE_LENGTH_R_MEASURE: f64 = f64::NAN;

/// The mode 0 (+40): `execute` calls `full_pre_solve`.
pub const MODE_FULL: i32 = 0;

/// The mode 1 (+40): `execute` calls `solve_constraints(0, true)`. The constructor does not write it.
pub const MODE_SOLVE: i32 = 1;

/// The mode 2 (+40): `execute` does nothing and gives 0.
pub const MODE_NONE: i32 = 2;

/// A `DCM2_subdiagram_pre_solve`. The g2 globals (+0), the manager globals (+8), the system (+16), and the
/// subdiagram (+24) are the arguments of the functions of the port. The cache of the caller (+48) is an argument of
/// [`System::execute_pre_solve`].
#[derive(Clone, PartialEq, Debug)]
pub struct PreSolve {
    /// The mode (+40): [`MODE_FULL`], [`MODE_SOLVE`], or [`MODE_NONE`]
    pub mode: i32,
    /// The own cache (+32): the constructor makes it after the jiggle, if the mode is not 2
    pub cache: Option<StateCache>,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_pre_solve(subdiagram, cache, with_cache)` (0x86d7c0). O(n + m).
    ///
    /// The mode is 2 if one of these conditions is true, else 0:
    ///
    /// - The subdiagram has a PGM loop dimension row (`contains_a_pgm_loop_dimension_row`, 0xab0130: a row of the list
    ///   +304 with the type 50). Measured in the PGM session of the seed 3012: with the loop row, `resolvable` makes
    ///   no trial solve.
    /// - The object at partition +3280 asks for it (slots 80 and 208). The port has no such object.
    /// - Option 1038100 is on (with no object at +3280).
    /// - An end of a d node record is a regenerated parametric that is a member, or whose set is a member
    ///   (`contains_a_regenerated_parametric`, 0xaaffd0, [`Self::contains_a_regenerated_parametric`]), or slot 104 of
    ///   the subdiagram is true. Slot 104 is `contains_pp_symmetry` (0xaa34b0, which gives 0) for a plain subdiagram,
    ///   and `local_subdiagram()` (0x683300, which gives 1) for a `DCM2_local_subdiagram` ([`Subdiagram::local`]). A
    ///   spline member that is not a regenerated parametric does not block the pre-solve: measured with `gdb` in the
    ///   api sessions of the seeds 1274 and 1730, `seek_numerical` runs `full_pre_solve` with the residuals of the
    ///   equation first.
    /// - `with_cache` (the parameter byte 4) is clear.
    ///
    /// With the mode 0, the pre-solve makes its own [`StateCache`] of the present state.
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130): the trial path of the local subdiagram of the point 9
    /// makes one state cache, the cache of `resolvable`. Thus the pre-solve has the mode 2 and no cache.
    #[must_use]
    pub fn pre_solve(&self, s: &Subdiagram, with_cache: bool) -> PreSolve {
        let regenerated = self.contains_a_regenerated_parametric(s);
        let loop_row = s.rows.iter().any(|row| row.loop_row.is_some());
        let blocked = loop_row || self.globals.options.get(X2D_BEHAVIOUR) != 0 || regenerated || s.local;
        if blocked || !with_cache {
            return PreSolve {
                mode: MODE_NONE,
                cache: None,
            };
        }
        PreSolve {
            mode: MODE_FULL,
            cache: Some(self.state_cache(s, false)),
        }
    }

    /// `DCM2_subdiagram_pre_solve::execute()` (0x871360): the result is the strategy of `matrix_rank`. O(n + m) and
    /// the cost of the solve.
    ///
    /// 1. [`System::solve_external_equal_dists`] (0x86d980): it changes only a fixed `DCM2_external_equal_dist` (a
    ///    size of the application) and the equal sizes of the members with its component.
    /// 2. The mode 1 calls `solve_constraints(0, true)`, the mode 2 gives 0, and the mode 0 calls `full_pre_solve`.
    /// 3. If the result is 0 (not for the mode 2): the restore of the own cache with the detail 1, the regeneration
    ///    of the members with active dependees (the types 4 to 6), and the delete of the own cache.
    ///
    /// `main` is the cache of `resolvable` (+48), which `full_pre_solve` restores on its path with
    /// `try_second_pre_solve`.
    ///
    /// # Panics
    ///
    /// For the panics of [`System::solve_external_equal_dists`], of [`Self::full_pre_solve`], and of
    /// [`Self::solve_constraints`].
    pub fn execute_pre_solve(&mut self, pre: &mut PreSolve, s: &mut Subdiagram, main: &StateCache) -> bool {
        self.solve_external_equal_dists(s);
        let result = match pre.mode {
            MODE_NONE => return false,
            MODE_SOLVE => self.solve_constraints(s, 0, true),
            _ => self.full_pre_solve(pre, s, main),
        };
        if !result {
            if let Some(cache) = pre.cache.take() {
                self.restore_state_from_cache(&cache, s, RESTORE_DETAIL_1);
            }
            assert!(
                s.g.iter().all(|r| !(4..=6).contains(&self.geometry(r.node).kind.0)),
                "regenerate_during_compute (execute, 0x871360) is not in the slice"
            );
        }
        result
    }

    /// `DCM2_subdiagram_pre_solve::full_pre_solve()` (0x871240).
    ///
    /// 1. [`Self::jiggle_dimension_values`], then the pre-solve cases 1 to 4 until one gives a value that is not 0,
    ///    and else the case 5.
    /// 2. `solve_constraints(0, true)` with the byte +373 set. A result that is not 0 gives 1.
    /// 3. Else `presolve_without_dimensions` (0x870d70) with the own cache. A result that is not 0 gives 1.
    /// 4. Else, if [`Self::try_second_pre_solve`] is true: the restore of `main` (the cache of `resolvable`, +48)
    ///    with the detail 1, `jiggle_and_restart(0.1, false)`, a new state cache of the present state, and
    ///    `presolve_without_dimensions` with that cache and the byte +373 set. Its result is the result.
    ///
    /// # Panics
    ///
    /// For the panics of the cases, of `solve_constraints`, and of the pre-solve without the dimensions.
    pub fn full_pre_solve(&mut self, pre: &mut PreSolve, s: &mut Subdiagram, main: &StateCache) -> bool {
        self.jiggle_dimension_values(s);
        let case = self.pre_solve_case_1(s)
            || self.pre_solve_case_2(s)
            || self.pre_solve_case_3(s)
            || self.pre_solve_case_4(s);
        if !case {
            let _ = self.pre_solve_case_5(s);
        }
        s.flag_373 = true;
        let solved = self.solve_constraints(s, 0, true);
        s.flag_373 = false;
        if solved {
            return true;
        }
        let cache = pre
            .cache
            .clone()
            .expect("the mode 0 of the pre-solve has its own cache");
        if self.presolve_without_dimensions(s, &cache) {
            return true;
        }
        if !self.try_second_pre_solve(s) {
            return false;
        }
        self.restore_state_from_cache(main, s, RESTORE_DETAIL_1);
        let _ = self.jiggle_and_restart(s, 0.1, false);
        let second = self.state_cache(s, false);
        s.flag_373 = true;
        let result = self.presolve_without_dimensions(s, &second);
        s.flag_373 = false;
        result
    }

    /// `DCM2_subdiagram_pre_solve::try_second_pre_solve()` (0x86db10): `true` if a second pre-solve without the
    /// dimensions can help. O(n + m).
    ///
    /// 1. With `t = 0.002 · S`: a member circle (type 2 or 12) with `t > r` (`ja`, slot 432 with 1) gives `true`.
    /// 2. A v record that is a d node (slot 24) with an actual d node (slot 520) of the type 0 and
    ///    `|solved_value| ≤ t` (slot 760) gives `true` if its row (slot 824, `numeric_v`, +8) has active rows and
    ///    the type (slot 416) 10. Only a `DCM2_pp_on_l_row` has the type 10 (0x6cee70): a `DCM2_dimension_row` has
    ///    the type 1 (0x6cedb0). The solved value of each such d node ([`Self::solved_value`]) can read a part child:
    ///    measured with `gdb` in the CAD model of the seed 13958 (size 30), `DCM2_dm_measured_value` of a
    ///    renormalised DISTANCE reads the direction, then the base point of its line.
    ///
    /// # Panics
    ///
    /// For a member of the type 12, and for the panics of [`Self::solved_value`].
    #[must_use]
    pub fn try_second_pre_solve(&self, s: &Subdiagram) -> bool {
        let limit = 0.002 * s.size.expect("estimate_size runs before the pre-solve").size;
        for r in &s.g {
            match self.geometry(r.node).kind.0 {
                2 => {
                    if limit > self.circle_radius(r.node, true) {
                        return true;
                    }
                }
                12 => {
                    panic!("slot 432 of a member of the type 12 (try_second_pre_solve, 0x86db10) is not in the slice")
                }
                _ => {}
            }
        }
        for r in &s.v {
            // Slot 24 (`a_d_node`) and slot 520 (`actual_d_node`, the d node itself) of the v record, then the type 0.
            let VNode::D(d) = r.node else { continue };
            if self.d_nodes[d].kind.0 != 0 {
                continue;
            }
            // `andpd`, then `comisd` with `jbe`: a NaN does not pass.
            if !crate::branch::jbe(self.solved_value(d).abs(), limit) {
                continue;
            }
            // Slot 824 (`numeric_v`) of the d node, then its matrix row (+8): only a `DCM2_pp_on_l_row` has the type
            // 10 (0x6cee70). Measured with `gdb` in the API model of the seed 4677: a removed distance of two points
            // on a line asks for the second pre-solve.
            let row = (s.v.iter().position(|v| v.node == VNode::D(d))).and_then(|i| s.row_of_record(i));
            if row.is_some_and(|i| s.rows[i].n_active_rows() != 0 && s.rows[i].pp_on_l.is_some()) {
                return true;
            }
        }
        false
    }

    /// `DCM2_subdiagram_pre_solve::presolve_without_dimensions(cache)` (0x870d70): a solve without the rows of the
    /// dimensions. The result is `true` if the solve converged and no removed dimension measures less than L.
    /// O(m) and the cost of the solve.
    ///
    /// 1. The result is `false` if S (+240) is not less than `(L / A) · 10`.
    /// 2. m becomes 0. The walk of the rows starts at the tail of the list +304 and follows +24, thus it has the
    ///    order of the construction. A row stays if its node (`my_rnode`, slot 83, else `my_dnode`, slot 82) is
    ///    null, if slot 82 of the node is true ([`Self::v_renormalised`]), if the node has a variable (+128,
    ///    [`Self::v_has_variable`]), or if [`Self::solve_constraints_row`] keeps it. A row that stays gets the next
    ///    row numbers (`set_row_numbers_from`, 0x6dbff0), and m increases. Each other row gets −1 (`omit_row`,
    ///    0x6dbf50), and its node goes onto a stack with a flag.
    /// 3. s (+164) becomes max(m, n). With no removed node, the result is `false`.
    /// 4. The restore of `cache` with the detail 1, [`Self::jiggle_dimension_values`], `solve_constraints(0, true)`,
    ///    and [`Subdiagram::restore_rows`].
    /// 5. If the solve converged: slot 360 of each row with a flagged d node (`my_dnode`, slot 656). Slot 360 of a
    ///    dimension row is 0x6cf2e0, which gives 1 and changes nothing.
    /// 6. The walk of the stack from its top, thus from the last removed node: the measured value of each node
    ///    ([`Self::removed_measured_value`]) must not be less than L in absolute value (`ja`).
    ///
    /// The calls 2 and 3 of `k2c_over_defined` (measured with `gdb`): S = 6, the coincident 14 keeps the row 0, and
    /// the distances 12 and 13 are removed. The solve gives 1, the measured values of 13 and 12 are approximately
    /// 6.71 and 6.34, and the result is 1.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::solve_constraints_row`], of the solve, and of [`Self::removed_measured_value`].
    pub fn presolve_without_dimensions(&mut self, s: &mut Subdiagram, cache: &StateCache) -> bool {
        let size = s.size.expect("estimate_size runs before the pre-solve").size;
        let r = self.globals.resolutions;
        if size >= r.linear / r.angular * 10.0 {
            return false;
        }
        let mut removed = Vec::new();
        // An equation row has no node (slots 83 and 82 give null), thus it stays.
        let _ = s.renumber_rows(|row| match row {
            RowRef::Matrix(row) => {
                // A scale row has no node (slots 83 and 82 give null), thus it stays.
                // A loop row has no d node (slot 82, `my_dnode`, gives null), thus it stays too.
                let keep = row.scale.is_some()
                    || row.loop_row.is_some()
                    || self.v_renormalised(row.d)
                    || self.v_has_variable(row.d)
                    || self.solve_constraints_row(row);
                if !keep {
                    removed.push(row.d);
                }
                keep
            }
            RowRef::Equation(_) => true,
        });
        s.side = s.m.max(s.n);
        if removed.is_empty() {
            return false;
        }
        self.restore_state_from_cache(cache, s, RESTORE_DETAIL_1);
        self.jiggle_dimension_values(s);
        let solved = self.solve_constraints(s, 0, true);
        s.restore_rows();
        if !solved {
            return false;
        }
        for &v in removed.iter().rev() {
            if let Some(value) = self.removed_measured_value(v)
                && r.linear > value.abs()
            {
                return false;
            }
        }
        true
    }

    /// The test of `presolve_without_dimensions` (0x870d70) for a variable (+128) of the node of a row: a d node
    /// with a variable keeps its row. The variable is a public variable or the variable g node of a chain
    /// ([`Self::v_variable_g`]), and an r node has none in the port (task B.2). O(g) in the g nodes.
    #[must_use]
    pub fn v_has_variable(&self, v: VNode) -> bool {
        self.v_variable_g(v).is_some()
    }

    /// The measured value of a node that `presolve_without_dimensions` (0x870d70) removed, or `None` if the measure
    /// fails. O(1).
    ///
    /// - An r node (slot 24 is false): slot 736, `DCM2_r_node::measured_value` (0x93e1f0). For the radius (type 3)
    ///   of a circle, this is the transformed radius. For the MAJOR_RADIUS (10) and the MINOR_RADIUS (11) of an
    ///   ellipse, it is the transformed radius of the ellipse. A PATTERN_VALUE (27) gives `pattern_sense ·
    ///   pattern_value` of its pattern node (slot 96 is the integer +424 of a circular pattern, and 1 for a linear
    ///   pattern), and the type 61 gives 1.0. A CURVE_LENGTH (25) gives [`CURVE_LENGTH_R_MEASURE`] (NaN).
    /// - A d node (slot 24 is true): slot 744, `measure_dimension(&m, 0, 0, 0, 0, 0)` (0x415ac0), refer to
    ///   [`Self::presolve_measure_dimension`].
    ///
    /// # Panics
    ///
    /// For an r node that is not the radius of a circle, a radius of an ellipse, a pattern value, a size value, or a
    /// curve length, and for the
    /// panics of [`Self::presolve_measure_dimension`].
    #[must_use]
    pub fn removed_measured_value(&self, v: VNode) -> Option<f64> {
        match v {
            VNode::R(n) => {
                // The geometry is the g node of the list of the radius bond (`*(*(r +120) +8) +24`), which is a
                // position child after `split_position`, and not the geometry node +240.
                let (kind, g) = (self.r_nodes[n].kind.0, self.radius_bond_owner(n));
                // The cases 3, 10, and 11 go to `DCM2_dm_measured_radius` (0x38a9a0): the slots 54, 57, and 58 with
                // `true`.
                match (kind, self.geometry(g).kind.0) {
                    (3, 2) => Some(self.circle_radius(g, true)),
                    (10, 3) => Some(self.ellipse_major_radius(g, true)),
                    (11, 3) => Some(self.ellipse_minor_radius(g, true)),
                    // PATTERN_VALUE: `pattern_sense · pattern_value` of the pattern node (slot 135 of the g node,
                    // the node itself), as `r_hit_measured_value` of the scalable search reads it.
                    (27, pattern) => {
                        let sense = if pattern == GeometryKind::CIRCULAR_PATTERN.0 {
                            self.circular_sense(g)
                        } else {
                            1
                        };
                        Some(f64::from(sense) * self.pattern_value(g, true))
                    }
                    (61, _) => Some(1.0),
                    // DISTANCE_SIZE_VALUE: slot 268 of the size (the node itself), then slot 377 (`size`).
                    (39, 11) => Some(self.equal_scalar_size(g)),
                    // CURVE_LENGTH: the original does not write the value (original UB), refer to
                    // `CURVE_LENGTH_R_MEASURE`.
                    (25, _) => Some(CURVE_LENGTH_R_MEASURE),
                    _ => panic!("DCM2_r_node::measured_value (0x93e1f0) of the type {kind} is not in the slice"),
                }
            }
            VNode::D(d) => self.presolve_measure_dimension(d),
        }
    }

    /// `DCM2_d_node::measure_dimension(&m, false, false, false, null, null)` (slot 93, 0x415ac0) of a d node that
    /// `presolve_without_dimensions` (0x870d70) removed. The result is m, or `None` if the measure gives `false`.
    /// O(1).
    ///
    /// 1. An offset (+296 bit 2) goes to `measure_offset_dimension` (0x409e80).
    /// 2. The arguments a4 = `false` select the ends of the bonds (+120 and its pair +64), as the port reads them.
    /// 3. A DISTANCE (type 0) with a directed record (`DCM2_d_node::directed_distance`, 0x408630) goes to
    ///    `measure_directed_distance(&m, false, null, null)` (0x4157f0, [`Self::measure_directed_distance`]).
    /// 4. Each other DISTANCE goes to `measure_undirected_distance(&m, false, false, false, null, null)` (0x40a310).
    ///    With a2 = `false`, slot 760 does not run. Its call `DCM2_dm_distance(&m, g1, g2, data, root, false, 0.0,
    ///    null, null, null, false)` (0x395570), with the root +244, is the same call as slot 92 of the base class
    ///    ([`Self::d_measured_value_in_present_state`]): the path of `DCM2_m_1d` for the root 0 with no help point and
    ///    for two lines, else the dimension points of the help points. With a3 = `false`, the signs of the roots do
    ///    not change m. Last, `DCM2_dm_factorisable_chirality(g1, g2)` and the bit 0 of the data byte +122 can negate
    ///    m. The caller reads only |m|, thus the port does not do that last step.
    /// 5. An ANGLE (type 1) gives `DCM2_dm_measured_value(1, &m, g1, g2)` (0x38aaa0), and the result is always true.
    ///    The function reads only the direction (slot 172) of each line, thus a part child with no cache records only
    ///    its direction (`measured_value_reads`, measured with `gdb` in the CAD seed 28158).
    ///
    /// Measured with `gdb` (a breakpoint on 0x415ac0 with a return address in 0x870d70, and m after `finish`) in the
    /// generated models of the profile `cad` with the seeds 1457 and 2484: each of the 15 measures of the first call in
    /// 1457 and of the 8 measures of the two calls in 2484 agrees with the port bit for bit. These DISTANCE d nodes have the roots 0, 73,
    /// and 79 (help points), for example m = 0x3fff0cb5a688de91 for the root 79 and 0x3fd124772320570d for the root
    /// 73 in 1457.
    ///
    /// # Panics
    ///
    /// For an offset, for a type other than DISTANCE and ANGLE (task N.3), for an ANGLE that
    /// [`dm_measured_value`] does not measure, and for the panics of [`Self::measure_directed_distance`] and
    /// [`Self::d_measured_value_in_present_state`].
    #[must_use]
    pub fn presolve_measure_dimension(&self, d: Id<DNode>) -> Option<f64> {
        let node = &self.d_nodes[d];
        assert!(
            node.flags & 4 == 0,
            "measure_offset_dimension (0x409e80) of measure_dimension in presolve_without_dimensions (0x870d70) \
             comes with task N.3"
        );
        match node.kind {
            ConstraintKind::DISTANCE => {
                let (measured, m) = if self.d_directed_distance(d).0 == 0 {
                    self.d_measured_value_in_present_state(d)
                } else {
                    self.measure_directed_distance(d)
                };
                measured.then_some(m)
            }
            ConstraintKind::ANGLE => {
                let [h1, h2] = node.bonds;
                let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
                // `DCM2_dm_measured_value` of two lines reads only the two directions of a part child.
                self.measured_value_reads(node.kind, g1, g2);
                let ends = [g1, g2].map(|g| self.quiet_view_value(g));
                let m = dm_measured_value(node.kind, &ends[0], &ends[1], self.globals.resolutions.angular);
                Some(m.expect("DCM2_dm_measured_value of an ANGLE in presolve_without_dimensions has a value"))
            }
            kind => panic!(
                "measure_dimension (0x415ac0) of the d node type {} in presolve_without_dimensions (0x870d70) comes \
                 with task N.3",
                kind.0
            ),
        }
    }

    /// Slot 632 of a row, `solve_constraints_row`: `true` if the row stays in a solve without the dimensions. O(1).
    ///
    /// - A `DCM2_var_parameter_row` (0x6cf240): false. Measured with `gdb` in the `api` session of the seed 4601:
    ///   `remove_dimensions` (0x75f870) omits the row, and the Newton loop then solves the other rows.
    /// - A dimension row (0x6d3330): true for a d node that is not a dimension (`a_dimension`). Then a d node with a
    ///   variable (+128) gives true if [`Self::rigid_equation_variable`] of the variable is true, else the tests
    ///   continue. Then an internal equal dimension (+288,
    ///   an equal handler) gives true. Then [`Self::numerical_occ_rigid_renormalised_distance`] and
    ///   [`Self::numerical_occ_rigid_renormalised_angle`]. Last, the rigid bit (+232 bit 0).
    /// - A radius row (0x6d3200): [`Self::rigid_renormalised_radius`], then the rigid bit. An r node of the port has
    ///   no variable (+128), thus the last test (`rigid_equation_variable`) does not occur.
    ///
    /// `presolve_without_dimensions` (0x870d70) also keeps a row if its node (`my_rnode`, slot 83, else `my_dnode`,
    /// slot 82) is null, if slot 82 of the node is true ([`Self::v_renormalised`]), or if the node has a variable
    /// (+128, [`Self::v_has_variable`]). Each matrix row of the port has a node, thus the first test gives `false`.
    #[must_use]
    pub fn solve_constraints_row(&self, row: &MatrixRow) -> bool {
        // Slot 632 of a singular tangent row, of a pattern row, and of a scale row (0x6cf2e0) gives 1.
        if row.singular.is_some() || row.pattern.is_some() || row.scale.is_some() {
            return true;
        }
        // Slot 632 of a loop row (0x6e32e0) is slot 370 of its hub (`is_centroid`).
        if let Some(lr) = &row.loop_row {
            return self.hub_is_centroid(lr.hub);
        }
        // Slot 632 of a `DCM2_var_parameter_row` is 0x6cf240, which gives 0.
        if row
            .parameter
            .as_deref()
            .is_some_and(|p| p.kind == super::parameter_row::ParameterRowKind::Var)
        {
            return false;
        }
        match row.d {
            VNode::R(n) => self.rigid_renormalised_radius(n) || self.r_nodes[n].rigid,
            VNode::D(d) => {
                let node = &self.d_nodes[d];
                if !a_dimension(node.kind) {
                    return true;
                }
                if self
                    .v_variable_g(row.d)
                    .is_some_and(|v| self.rigid_equation_variable(v))
                {
                    return true;
                }
                if self.an_internal_equal_dimension(d)
                    || self.numerical_occ_rigid_renormalised_distance(d)
                    || self.numerical_occ_rigid_renormalised_angle(d)
                {
                    return true;
                }
                node.rigid
            }
        }
    }

    /// Slot 82 (+656) of the node of a row: [`Self::d_renormalised`] for a d node, and [`Self::r_renormalised`] for
    /// an r node. Slot 82 of a `DCM2_renormalise_r_node` (0x93dec0) gives 1, and the base function of a
    /// `DCM2_r_node` (0x93dd40, `defining`) gives 0. O(log n) in the renormalised d nodes.
    #[must_use]
    pub fn v_renormalised(&self, v: VNode) -> bool {
        match v {
            VNode::D(d) => self.d_renormalised(d),
            VNode::R(r) => self.r_renormalised(r),
        }
    }

    /// `DCM2_r_node::rigid_renormalised_radius()` (0x940400): with option 10170 (`FSOLVE_ALL_OVER_RIGID`,
    /// `solve_over_rigid_sets_not_as_pre_v48`, 0x68ba40), slot 82 of the r node ([`Self::r_renormalised`]). Else
    /// `false`. O(1).
    #[must_use]
    pub fn rigid_renormalised_radius(&self, r: Id<RNode>) -> bool {
        self.globals.options.flag(SOLVE_ALL_OVER_RIGID) && self.r_renormalised(r)
    }

    /// Slot 82 (+656) of the d node `d`: `DCM2_renormalise_d_node::renormalised` (0x3fe3a0, the function of
    /// `DCM2_directed_d_node::directed`) gives 1. The base function (0x3fe240) of a `DCM2_d_node` gives 0, and a
    /// `DCM2_directed_d_node` does not replace the slot. O(log n) in the renormalised d nodes.
    #[must_use]
    pub fn d_renormalised(&self, d: Id<DNode>) -> bool {
        self.split_nodes.renormalised.contains_key(&d)
    }

    /// `DCM2_d_node::numerical_occ_rigid_renormalised_distance()` (0x4060f0). O(log n) in the renormalised d nodes.
    ///
    /// The result is `true` only if all of these conditions are true:
    ///
    /// - `solve_over_rigid_sets_not_as_pre_v48` (0x68ba40) of the manager: option 10170 (`FSOLVE_ALL_OVER_RIGID`).
    /// - The type (+236) is 0 (DISTANCE).
    /// - Slot 82 ([`Self::d_renormalised`]) is true.
    /// - Slot 122 (`is_a_minimum`) is false.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 174: the renormalised d nodes (vtable 0xdbbea0) have the
    /// type 0, slot 82 0x3fe3a0, and slot 122 0x287540 (the base `DCM2_v_node::is_a_minimum`), and each call from
    /// 0x6d3386 gives 1.
    #[must_use]
    pub fn numerical_occ_rigid_renormalised_distance(&self, d: Id<DNode>) -> bool {
        self.globals.options.flag(SOLVE_ALL_OVER_RIGID)
            && self.d_nodes[d].kind == ConstraintKind::DISTANCE
            && self.d_renormalised(d)
            && !self.is_a_minimum(d)
    }

    /// `DCM2_d_node::numerical_occ_rigid_renormalised_angle()` (0x406160). O(log n) in the renormalised d nodes.
    ///
    /// With option 10170, the type (+236) 1 (ANGLE), and slot 82 ([`Self::d_renormalised`]), the result is slot 147
    /// (`between_rigid(false)`, [`Self::d_between_rigid`]) of the d node. If that is false, the result is slot 147 of
    /// the partner (slot 163, `renormalise_partner`, 0x3fe4f0: +312). Each renormalised d node has the base slot 147
    /// (0x4008d0, measured with `gdb` in seed 174 of the CAD profile).
    #[must_use]
    pub fn numerical_occ_rigid_renormalised_angle(&self, d: Id<DNode>) -> bool {
        if !self.globals.options.flag(SOLVE_ALL_OVER_RIGID)
            || self.d_nodes[d].kind != ConstraintKind::ANGLE
            || !self.d_renormalised(d)
        {
            return false;
        }
        self.d_between_rigid(d, false) || self.d_between_rigid(self.split_nodes.renormalised[&d].partner, false)
    }

    /// `DCM2_d_node::between_rigid(flag)` (slot 147, 0x4008d0, and its part 0x400840) of a d node with the base slot.
    /// O(1).
    ///
    /// A d node with a variable (+128) gives `false`. Without `flag`, a d node with an equal size (slot 77) gives
    /// `false`. Then the result is `true` if slot 94 (`unmovable(false)`) of the two ends (the first bond +120 and its
    /// pair) is true. Else it is `true` only if the set of the first end (`my_set(true)`: a set of the type 10, a
    /// rigid set) is not null and is the set of the second end.
    #[must_use]
    pub fn d_between_rigid(&self, d: Id<DNode>, flag: bool) -> bool {
        if self.v_variable_g(VNode::D(d)).is_some() || (!flag && self.equal_size_of_d(d).is_some()) {
            return false;
        }
        let [g1, g2] = self.d_ends(d);
        if self.unmovable(g1) && self.unmovable(g2) {
            return true;
        }
        // `DCM2_g_node::my_set(true)` (0x5f3c90) gives null for a set that is not of the type 10.
        let rigid_set = |g: Id<GNode>| self.my_set(g).filter(|&set| self.geometry(set).kind.0 == 10);
        rigid_set(g1).is_some_and(|set| rigid_set(g2) == Some(set))
    }

    /// `DCM2_subdiagram_pre_solve::jiggle_dimension_values()` (0x86dc80): add a small value to each dimension value
    /// of the v records. O(m).
    ///
    /// With `J = S / 1000` and `Ja = (J · A) / L` (the resolutions of the manager globals), and a counter i that
    /// goes 1, 2, …, 250, 1, and so on, `f = i / 249 + 1`:
    ///
    /// - A v record that is rigid (bit 0 of +232), an e node, or not a dimension (`a_dimension`) does not change.
    /// - An angle (`an_angle`, slot 840: `angle(false)` for a d node, `DCM2_r_node::an_angle` (0x93e9f0) for an r
    ///   node) gets `fmod(f · Ja + v, 2π)`.
    /// - Another dimension gets `J · f + v`. The original limits the increment to `0.1 · v · f` only for a v node
    ///   with an actual node (slot 536) that is not `defining` (slot 656 of that node). Then, if the increment is
    ///   more than `0.1 · v · f`, and `(0.1 · v · f) / 250` is more than L, the value becomes `v + 0.1 · v · f`.
    ///   Slot 536 of a `DCM2_d_node` is `actual_d_node` (0xb85430), which gives null. Slot 536 of an r node is
    ///   `actual_r_node` (0x93de10), which gives the r node. Its slot 656 is `defining` (0x93dd40), which gives 0, for
    ///   a plain r node, and `renormalised` (0x93dec0), which gives 1, for a `DCM2_renormalise_r_node`
    ///   ([`Self::r_renormalised`]). Thus the limit applies only to an r node that is not renormalised.
    ///
    /// `set_fvalue` writes the value (+48) with no other change. The first loop of the original calls slot 2480
    /// (`variable_g`, 0x60e5f0) of each member and ignores the result. The last loop changes the variable of each
    /// member with a variable g node (slot 2480). Slot 2480 of a plain g node gives null.
    ///
    /// The last loop: the counter continues, and the `DCM2_variable` (+208 of the variable g node, slot 309) gets
    /// `DCM2_scalar_freedom::set_value(f · J + value(true), is_rigid())` (0x59a410). The flag `is_rigid` (slot 12,
    /// 0xb7bb50) changes only the rigid transform +112 in the apply state 4, which the port does not keep: refer to
    /// [`crate::model::scalar_freedom::set_value`].
    ///
    /// # Panics
    ///
    /// For a member that is the variable of a chain: task N.3.
    pub fn jiggle_dimension_values(&mut self, s: &Subdiagram) {
        assert!(
            s.g.iter()
                .all(|r| self.is_public_variable(r.node) || self.g_nodes[r.node].variable.is_none()),
            "the variable loop of jiggle_dimension_values (0x86dc80) for the variable of a chain comes with task N.3"
        );
        let size = s.size.expect("estimate_size runs before jiggle_dimension_values").size;
        let r = self.globals.resolutions;
        let jiggle = size / 1000.0;
        let angle_jiggle = (jiggle * r.angular) / r.linear;
        let mut counter = 0_u32;
        for v in &s.v {
            let (rigid, kind, angle, limited) = match v.node {
                VNode::D(d) => {
                    let d = &self.d_nodes[d];
                    (d.rigid, d.kind, d_node_angle(d.kind, false), false)
                }
                VNode::R(r) => {
                    let n = &self.r_nodes[r];
                    let circular = self.geometry(n.g_node).kind.0 == CIRCULAR_PATTERN;
                    (
                        n.rigid,
                        n.kind,
                        r_node_an_angle(n.kind, circular),
                        !self.r_renormalised(r),
                    )
                }
            };
            if rigid || !a_dimension(kind) {
                continue;
            }
            let data = self.data_mut(v.node);
            let value = data.value();
            counter = counter % 250 + 1;
            let factor = f64::from(counter) / 249.0 + 1.0;
            data.value = if angle {
                maths::fmod(factor * angle_jiggle + value, TAU)
            } else {
                let jiggled = jiggle * factor + value;
                let limit = 0.1 * value * factor;
                if limited && jiggled - value > limit && limit / 250.0 > r.linear {
                    value + limit
                } else {
                    jiggled
                }
            };
        }
        let state = self.globals.apply_state;
        for r in &s.g {
            if !self.is_public_variable(r.node) {
                continue;
            }
            counter = counter % 250 + 1;
            let factor = f64::from(counter) / 249.0 + 1.0;
            let data = self.public_variable_mut(r.node);
            let value = factor * jiggle + data.value_in(state);
            data.set_value_in(state, value);
        }
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_1()` (0x86dfe0): a spline (type 5) member that depends on three
    /// control points. Each other member gives no change, and the result is `false`. O(n).
    ///
    /// The function makes a `DCM2_apply_transforms` of the state 0, which its destructor undoes. A spline member acts
    /// only if it is a control point spline (`a_cp_dependent_spline`, the dependence +40 is 0) with three control
    /// points (slot 23, `n_control_points`). The other splines go to the next member (`LABEL_8`).
    ///
    /// # Panics
    ///
    /// For a control point spline member with three control points (task N.3).
    #[must_use]
    pub fn pre_solve_case_1(&self, s: &Subdiagram) -> bool {
        assert!(
            s.g.iter().all(|r| {
                self.geometry(r.node).kind.0 != 5 || {
                    let spline = self.spline(r.node);
                    spline.dependence != 0 || spline.control_nodes.len() != 3
                }
            }),
            "pre_solve_case_1 (0x86dfe0) of a control point spline with three control points is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_2()` (0x86e8a0): one circle member C (type 2 or 12), three v
    /// records, and three fixed neighbours. Else the result is `false`. O(1).
    ///
    /// The walk of the fixed neighbours from index 0 keeps the first alias parametric A1 (`an_alias_parametric`), then
    /// a second one A2. Each other neighbour must be the only point P (a second point, or a neighbour that is not a
    /// point, gives `false`). The flag f of the last neighbour is `true` if it was A1, else `true` if A2 was not
    /// known at its start. With P, A1, f `false`, and P dragged directly (`being_dragged_directly(false)`), the present
    /// transform of P (`DCM2_geometry::transform`) moves C (geometry slot 38 with `false`), and the result is `true`.
    /// Else `false`. Measured with `gdb` in `cad_37055_30`: the 14 calls give 0.
    pub fn pre_solve_case_2(&mut self, s: &Subdiagram) -> bool {
        if s.g.len() != 1 || s.v.len() != 3 || s.fixed.len() != 3 {
            return false;
        }
        let circle = s.g[0].node;
        if !matches!(self.geometry(circle).kind.0, 2 | 12) {
            return false;
        }
        let (mut first, mut second, mut point) = (None, None, None);
        let mut flag = false;
        for f in &s.fixed {
            let g = f.node;
            flag = second.is_none();
            if second.is_none() && self.an_alias_parametric(g) {
                if first.is_some() {
                    second = Some(g);
                    flag = false;
                } else {
                    first = Some(g);
                    flag = true;
                }
            } else {
                if self.geometry(g).kind != GeometryKind::POINT || point.is_some() {
                    return false;
                }
                point = Some(g);
            }
        }
        let (Some(p), Some(_)) = (point, first) else {
            return false;
        };
        if flag || !self.being_dragged_directly(p, false) {
            return false;
        }
        let view = self.bond_globals().view;
        let t = self.bond_geometry(p).transform(&view);
        self.gm_transform(circle, &t);
        true
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_3()` (0x86eab0): one circle member (type 2 or 12), three v
    /// records, and two fixed neighbours. Else the result is `false`. O(1).
    ///
    /// The fixed neighbours must be one point (type 0) and one alias parametric (`an_alias_parametric`, 0x591380).
    /// The loop gives `false` at the first neighbour that is not the first alias parametric, if that neighbour is
    /// not a point or a point is already known. In `o4_tangent_circles` the line 1 stops the loop.
    ///
    /// # Panics
    ///
    /// For a point and an alias parametric: the tests of the v records (a coincident, a tangent, and an internal
    /// equal parameter value) and the move of the circle are not in the slice.
    #[must_use]
    pub fn pre_solve_case_3(&self, s: &Subdiagram) -> bool {
        if s.g.len() != 1 || s.v.len() != 3 || s.fixed.len() != 2 {
            return false;
        }
        if !matches!(self.geometry(s.g[0].node).kind.0, 2 | 12) {
            return false;
        }
        let (mut point, mut alias) = (false, false);
        for f in &s.fixed {
            if alias || !self.an_alias_parametric(f.node) {
                if self.geometry(f.node).kind.0 != 0 || point {
                    return false;
                }
                point = true;
            } else {
                alias = true;
            }
        }
        assert!(
            !(point && alias),
            "pre_solve_case_3 (0x86eab0) of a circle with a point and an alias parametric is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_4()` (0x86eee0): one ellipse member E (type 3, no extension) and
    /// five v records. Else the result is `false`. O(v·b) in the v records and the bonds.
    ///
    /// The v array of the original (+64) holds the d, r, and e records, and the port keeps the e records in
    /// [`Subdiagram::equations`]. Each record from index 0 must be a d node (slot 3, `a_d_node`) with the type
    /// (+236 of `actual_d_node`) DISTANCE (0), COINCIDENT (6), or TANGENT (7). Else the result is `false`. With the
    /// bond h of the d node (+120), or its pair if the identity class of the end of h is 0 or less or not the class
    /// of E, the end G at the other end of h:
    ///
    /// - A point G: the record goes into the list.
    /// - A line or a circle G (the types 1, 2, and 12): the record goes into the list, but not for a DISTANCE.
    /// - Each other type: the result is `false`.
    ///
    /// A list of five records goes to `DCM2_t_e_5g` (0x8faec0), the ellipse through five conditions. Else the result
    /// is `false`. `gdb` measured 26 calls in the CAD seeds 4891, 1418, and 8056: each gave 0 and did not call
    /// `DCM2_t_e_5g`.
    ///
    /// # Panics
    ///
    /// For a list of five records: `DCM2_t_e_5g` and its `DCM2_quadratic_curve_solver` are not in the slice.
    #[must_use]
    pub fn pre_solve_case_4(&self, s: &Subdiagram) -> bool {
        if s.g.len() != 1 || s.v.len() + s.equations.len() != 5 || !s.equations.is_empty() {
            return false;
        }
        let e = s.g[0].node;
        if self.geometry(e).kind != GeometryKind::ELLIPSE {
            return false;
        }
        let class = self.g_nodes[e].identity_class;
        let mut listed = 0;
        for v in &s.v {
            let VNode::D(d) = v.node else {
                return false;
            };
            let kind = self.d_nodes[d].kind;
            if !matches!(kind.0, 0 | 6 | 7) {
                return false;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let end_class = self.g_nodes[self.bonds[h1].g_node].identity_class;
            let h = if end_class <= 0 || class != end_class { h2 } else { h1 };
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            match self.geometry(self.bonds[pair].g_node).kind.0 {
                0 => listed += 1,
                1 | 2 | 12 => listed += i32::from(kind != ConstraintKind::DISTANCE),
                _ => return false,
            }
        }
        assert!(
            listed != 5,
            "DCM2_t_e_5g (0x8faec0) of pre_solve_case_4 (0x86eee0) is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::restore_from_cache()` (0x86dac0): the restore of the own cache with the detail 1,
    /// and the delete of the cache. O(n + m).
    pub fn restore_pre_solve(&mut self, pre: &mut PreSolve, s: &mut Subdiagram) {
        if let Some(cache) = pre.cache.take() {
            self.restore_state_from_cache(&cache, s, RESTORE_DETAIL_1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    mod measure;

    /// The parameter byte 4 gives the mode 0 and a cache. Without it the mode is 2, and `execute` gives 0.
    #[test]
    fn the_parameter_byte_4_selects_the_mode() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let pre = s.pre_solve(&sub, true);
        assert_eq!(pre.mode, MODE_FULL);
        assert_eq!(pre.cache, Some(s.state_cache(&sub, false)));
        let mut none = s.pre_solve(&sub, false);
        assert_eq!((none.mode, none.cache.is_none()), (MODE_NONE, true));
        let main = s.state_cache(&sub, false);
        assert!(!s.execute_pre_solve(&mut none, &mut sub, &main));
    }

    /// The restore of the pre-solve writes back the state of its cache and deletes the cache.
    #[test]
    fn the_restore_of_the_pre_solve_deletes_the_cache() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let mut pre = s.pre_solve(&sub, true);
        let k = s.globals.apply_state.slot();
        let before = s.geometry(l2).slots.slots[k];
        s.geometry_mut(l2).slots.slots[k].tx += 1.0;
        s.restore_pre_solve(&mut pre, &mut sub);
        assert_eq!(s.geometry(l2).slots.slots[k], before);
        assert!(pre.cache.is_none());
    }

    /// Each dimension gets the next increment in the order of the v records. The coincident does not change.
    #[test]
    fn the_jiggle_of_the_dimension_values() {
        let (mut s, [_, l2, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        let before: Vec<f64> = d.iter().map(|&x| s.d_nodes[x].data.value).collect();
        s.jiggle_dimension_values(&sub);
        let r = s.globals.resolutions;
        let mut counter = 0.0;
        for v in &sub.v {
            let node = v.d_node("the test");
            let i = d.iter().position(|&x| x == node).expect("a d node of the model");
            let after = s.d_nodes[node].data.value;
            match i {
                1 => assert_eq!(after, before[1], "the coincident"),
                0 => {
                    counter += 1.0;
                    let f = counter / 249.0 + 1.0;
                    let expected = maths::fmod(f * ((0.001 * r.angular) / r.linear) + 0.5, TAU);
                    assert_eq!(after.to_bits(), expected.to_bits(), "the angle");
                }
                _ => {
                    counter += 1.0;
                    let f = counter / 249.0 + 1.0;
                    assert_eq!(after.to_bits(), (0.001 * f + before[i]).to_bits(), "a distance");
                }
            }
        }
        assert!(!s.pre_solve_case_1(&sub) && !s.pre_solve_case_2(&sub) && !s.pre_solve_case_3(&sub));
        assert!(!s.pre_solve_case_4(&sub) && !s.pre_solve_case_5(&sub));
    }

    /// A subdiagram with 6 members, 12 v records, and 2 fixed neighbours, as in the drag of `c8_polygon`, has no e
    /// record. Thus `pre_solve_case_5` gives `false`.
    #[test]
    fn a_large_subdiagram_with_no_equation_is_not_the_case_5() {
        let (mut s, [_, l2, ..], _) = crate::numeric::subdiagram::tests::free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let (g, v) = (sub.g.clone(), sub.v.clone());
        sub.g.extend(g.iter().cycle().take(4).cloned());
        sub.v.extend(v.iter().cycle().take(8).cloned());
        assert_eq!((sub.g.len(), sub.v.len(), sub.fixed.len()), (6, 12, 2));
        assert!(sub.equations.is_empty());
        assert!(!s.pre_solve_case_5(&sub));
    }

    /// The calls 2 and 3 of `o4_tangent_circles`: the radius 11 is the only dimension of the three records, and gets
    /// the bits that `gdb` measures after `execute` (0xacaad1). The line 1 stops `pre_solve_case_3`. A large jiggle of
    /// an r node stops at `0.1 · v · f`.
    #[test]
    fn the_jiggle_of_the_radius_record_agrees_with_the_original() {
        let (mut s, sub, d) = crate::numeric::subdiagram::tests::circle_2_alone();
        let r11 = sub.v[2].node;
        s.jiggle_dimension_values(&sub);
        assert_eq!(s.data(r11).value.to_bits(), 0x3ff0_0839_9305_23fc);
        assert_eq!(s.d_nodes[d[0]].data.value.to_bits(), 0);
        assert!(!s.pre_solve_case_2(&sub) && !s.pre_solve_case_3(&sub) && !s.pre_solve_case_4(&sub));
        s.data_mut(r11).value = 0.001;
        s.jiggle_dimension_values(&sub);
        let f = 1.0_f64 / 249.0 + 1.0;
        assert_eq!(s.data(r11).value.to_bits(), (0.001 + 0.1 * 0.001 * f).to_bits());
    }

    /// A renormalised radius (slot 656 of a `DCM2_renormalise_r_node` gives 1) gets the full jiggle with no limit of
    /// `0.1 · v · f`. Slot 82 of its node keeps its row in the pre-solve without the dimensions. With option 10170,
    /// `rigid_renormalised_radius` also keeps the row through slot 632.
    #[test]
    fn a_renormalised_radius_has_no_jiggle_limit_and_keeps_its_row() {
        let (mut s, sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        let r11 = sub.v[2].node;
        let VNode::R(r) = r11 else {
            panic!("the third v record is the radius 11")
        };
        let _ = s.globals.options.set_key(SOLVE_ALL_OVER_RIGID, 0, || false);
        assert!(!s.v_renormalised(r11) && !s.rigid_renormalised_radius(r));
        s.r_nodes[r].renormalise = Some(crate::system::radius_freedom::Renormalise {
            freedom: sub.g[0].node,
            dword_264: 0,
        });
        s.data_mut(r11).value = 0.001;
        s.jiggle_dimension_values(&sub);
        let f = 1.0_f64 / 249.0 + 1.0;
        let size = sub.size.expect("a size").size;
        assert_eq!(s.data(r11).value.to_bits(), ((size / 1000.0) * f + 0.001).to_bits());
        assert!(s.v_renormalised(r11) && !s.rigid_renormalised_radius(r));
        let _ = s.globals.options.set_key(SOLVE_ALL_OVER_RIGID, 1, || false);
        assert!(s.rigid_renormalised_radius(r));
    }

    /// The rows of the dimensions 10, 12, and 14 of the free angle lines are not rigid, thus they go out of the solve.
    /// The coincident 11 stays. The solve of the coincident converges, and the measured values of 14, 12, and 10 are
    /// more than L, thus the result is 1. `restore_rows` gives the rows their numbers again.
    #[test]
    fn the_pre_solve_without_the_dimensions_of_the_free_angle_lines() {
        let (mut s, [l1, l2, p3, _], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        let kept: Vec<bool> = sub.rows.iter().map(|row| s.solve_constraints_row(row)).collect();
        let coincident = sub.rows.iter().map(|row| row.d == VNode::D(d[1]));
        assert!(kept.iter().copied().eq(coincident));
        assert!(d.iter().all(|&x| !s.v_has_variable(VNode::D(x))));
        let point = |g| s.view_value(g);
        let position = d3u::geom::Vec2::new(1.0, 1.0);
        assert_eq!(point(p3), crate::model::geometry::GeometryValue::Point { position });
        assert_eq!(s.removed_measured_value(VNode::D(d[3])), Some(maths::sqrt(2.0)));
        assert_eq!(s.removed_measured_value(VNode::D(d[2])), Some(1.0));
        let angle = dm_measured_value(
            ConstraintKind::ANGLE,
            &point(l1),
            &point(l2),
            s.globals.resolutions.angular,
        );
        assert_eq!(s.removed_measured_value(VNode::D(d[0])), angle);
        let (m, numbers) = (
            sub.m,
            sub.rows.iter().map(|row| row.numbers.clone()).collect::<Vec<_>>(),
        );
        let cache = s.state_cache(&sub, false);
        assert!(s.presolve_without_dimensions(&mut sub, &cache));
        assert_eq!(sub.m, m);
        assert!(sub.rows.iter().map(|row| &row.numbers).eq(numbers.iter()));
        let mut r = vec![0.0; 4];
        let _ = s.residuals(&sub, &mut r);
        let row = sub
            .rows
            .iter()
            .find(|row| row.d == VNode::D(d[1]))
            .expect("the coincident row");
        let k = usize::try_from(row.numbers[0]).expect("a row number");
        assert!(r[k].abs() < s.globals.resolutions.linear);
    }

    /// The circle 2 (r = 1) gives a second pre-solve only if `0.002 · S` is more than its radius. The lines have no
    /// circle, and their distances do not count.
    #[test]
    fn a_small_circle_gives_a_second_pre_solve() {
        let (s, mut sub, _) = crate::numeric::subdiagram::tests::circle_2_alone();
        assert_eq!(sub.size.map(|x| x.size), Some(2.0));
        assert!(!s.try_second_pre_solve(&sub));
        sub.size.as_mut().expect("the sizes").size = 501.0;
        assert!(s.try_second_pre_solve(&sub));
        sub.size.as_mut().expect("the sizes").size = 500.0;
        assert!(!s.try_second_pre_solve(&sub));
        let (s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        sub.size.as_mut().expect("the sizes").size = 1.0e6;
        assert!(!s.try_second_pre_solve(&sub));
    }

    /// After the jiggle of the trial path, the full pre-solve solves the free angle lines with the resolutions,
    /// moves the members, and clears +373 again.
    #[test]
    fn the_full_pre_solve_solves_the_free_angle_lines() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        let main = s.state_cache(&sub, false);
        assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
        let k = s.globals.apply_state.slot();
        let jiggled = s.geometry(l2).slots.slots[k];
        let mut pre = s.pre_solve(&sub, true);
        assert!(s.execute_pre_solve(&mut pre, &mut sub, &main));
        assert_ne!(s.geometry(l2).slots.slots[k], jiggled);
        let mut r = vec![0.0; 4];
        let _ = s.residuals(&sub, &mut r);
        assert!(s.check_convergence(&sub, &r, true));
        assert!(!sub.flag_373);
        s.restore_pre_solve(&mut pre, &mut sub);
        assert_eq!(s.geometry(l2).slots.slots[k], jiggled);
    }
}
