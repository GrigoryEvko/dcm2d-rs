//! The help parameters of a curve length d node from its value: `DCM2_curve_length_d_node::get_help_parameters`
//! (0x2f3e80) with `DCM2_dm_relax_curve_length_parameter` (0x392c70, one free end) and
//! `DCM2_dm_relax_curve_length_parameters` (0x393ef0, two free ends), and the Newton solves of their interfaces
//! `DCM2_curve_length_point_data` (vtable 0xd97880, a `DCM2_parasolve_NR1D`) and `DCM2_curve_length_points_data`
//! (vtable 0xd97ef8, a `DCM2_parasolve_NR2D`). `DCM2_curve_length_solve_object::compute` (0x2f3b80) reads them.

use dcm_frustum::app::Application;

use super::curve_length_row::{curve_limits, first_derivative, parametric_accuracy, total_curve_length};
use crate::compute::ComputeArgs;
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::BondGeometry;
use crate::construct::spline_root::{improve_curve_solution, parametric_derivatives};
use crate::measure::parametric::CurveData;
use crate::model::arena::Id;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::newton_1d::{Newton1d, Nr1Geometry, Nr1Interface, Nr1Limits};
use crate::system::newton_2d::{Newton2d, Nr2Derivs, Nr2Interface};
use crate::system::nodes::{DNode, GNode};

/// The side `DCM_PN_DEFAULT` (2) of the curve data of the Newton solves.
const PN_DEFAULT: i32 = 2;

/// The types of `CSWTCH_600` (0xb8dc60, indexed by the type − 2): a circle (2), a spline (5), a conic (6), and the types
/// 12 and 13. With the set types 7 thru 9, these types take the other branch of the two relaxes.
fn cswtch_600(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 5 | 6 | 7..=9 | 12 | 13)
}

/// The fields of a `DCM2_nr_info` that the two relaxes read after a solve: the solver kind (+4: 0 with no solve, 1
/// for a 1-D and 2 for a 2-D solve), the status (+8), and the results (+48 and +56).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
struct RelaxInfo {
    /// The solver kind (+4)
    kind: i32,
    /// The status of the solve (+8)
    status: i32,
    /// The results of the solve (+48, +56)
    result: [f64; 2],
}

impl RelaxInfo {
    /// `DCM2_nr_info::hit_maximum(curve)` (0x74c620) of a 2-D solve on one curve (the curve is the geometry of u
    /// (+32) and of v (+40)): u at the maximum (the statuses 8, 11, and 12, or a > |r₀ − hi|), else v at the maximum
    /// (the statuses 10, 11, and 13, or a > |r₁ − hi|). A curve with no limits gives `false`. O(1).
    fn hit_maximum(&self, limits: ParametricLimits, accuracy: f64) -> bool {
        if !limits.limited || !matches!(self.kind, 1 | 2) {
            return false;
        }
        if matches!(self.status, 8 | 11 | 12) || accuracy > (self.result[0] - limits.hi).abs() {
            return true;
        }
        self.kind == 2 && (matches!(self.status, 10 | 11 | 13) || accuracy > (self.result[1] - limits.hi).abs())
    }

    /// `DCM2_nr_info::hit_minimum(curve)` (0x74c4a0): as [`Self::hit_maximum`] with the statuses 7, 13, and 14 for u,
    /// 9, 12, and 14 for v, and the lower limit. O(1).
    fn hit_minimum(&self, limits: ParametricLimits, accuracy: f64) -> bool {
        if !limits.limited || !matches!(self.kind, 1 | 2) {
            return false;
        }
        if matches!(self.status, 7 | 13 | 14) || accuracy > (self.result[0] - limits.lo).abs() {
            return true;
        }
        self.kind == 2 && (matches!(self.status, 9 | 12 | 14) || accuracy > (self.result[1] - limits.lo).abs())
    }
}

/// `DCM2_curve_length_point_data` (vtable 0xd97880): the interface of the 1-D solve of
/// `DCM2_parametric_curve_length_point` (0x77fda0). The fields give their offsets.
#[derive(Clone, Copy, Debug)]
struct CurveLengthPointData<'a> {
    /// The curve (+8)
    curve: BondGeometry<'a>,
    /// The globals of the curve
    globals: BondGlobals,
    /// The byte +17: the solve moves the end 0, thus the length goes from the variable to the other end
    first: bool,
    /// The parameter of the other end (+24)
    other: f64,
    /// The value of the d node (+32)
    value: f64,
}

impl CurveLengthPointData<'_> {
    /// `DCM2_curve_length_point_data::get_data(&r, &d, c)` (0x76d420): with t the parameter of the curve data, the
    /// length L (slot 83, `total_curve_length` with `true`, `true`, `true`) from t to the other end for `first`, else
    /// from the other end to t. A failure of the length gives `false`. Else r = L − value, and d = |P′(t)| (slot 81,
    /// `curve_length_integrand`), negative for `first`, or 1.0 if |P′(t)| is not more than Lg². O(2^k) in the depth of
    /// the halves of the length.
    fn get_data(&self, t: f64) -> Option<(f64, f64)> {
        let (a, b) = if self.first { (t, self.other) } else { (self.other, t) };
        let length = total_curve_length(&self.curve, &self.globals, a, b)?;
        let r = length - self.value;
        let speed = first_derivative(&self.curve, &self.globals.view, t, true).length();
        let lg = self.globals.accuracy;
        let d = if speed > lg * lg {
            if self.first { -speed } else { speed }
        } else {
            1.0
        };
        Some((r, d))
    }
}

impl Nr1Interface for CurveLengthPointData<'_> {
    /// `DCM2_parasolve_NR1D::NR1_data(r, d, x)` (0x76e870): the curve data at x (`DCM2_curve_data`, the evaluator of
    /// slot 61 with the side `DCM_PN_DEFAULT`), then [`CurveLengthPointData::get_data`]. O(2^k).
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        let _ = parametric_derivatives(&self.curve, x, PN_DEFAULT, &self.globals);
        match self.get_data(x) {
            Some((rr, dd)) => {
                (*r, *d) = (rr, dd);
                true
            }
            None => false,
        }
    }

    /// `DCM2_curve_length_point_data::NR1_solved(r)` (0x784a10): Lg ≥ |r|.
    fn solved(&self, r: f64) -> bool {
        self.globals.accuracy >= r.abs()
    }

    /// `DCM2_curve_length_point_data::NR1_solved_low(r)` (0x784a30): L ≥ |r|.
    fn solved_low(&self, r: f64) -> bool {
        self.globals.linear >= r.abs()
    }

    /// `DCM2_parasolve_NR1D::NR1_max_step` (0x76d3d0): π/2 only for an ellipse.
    fn max_step(&self) -> Option<f64> {
        (self.curve.kind == GeometryKind::ELLIPSE).then_some(crate::system::newton_1d::ANGLE_MAX_STEP)
    }

    /// `DCM2_curve_length_point_data::NR1_bounds` (0x76ee70): slot 199 of a curve with limits (slot 70), else no
    /// handler.
    fn limits(&self) -> Nr1Limits {
        if curve_limits(&self.curve).limited {
            self.curve.nr1_curve_limits()
        } else {
            Nr1Limits::Default
        }
    }

    /// `DCM2_parasolve_NR1D::geom` (0x2e1430): the curve, with its parametric accuracy.
    fn geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.curve.kind,
            accuracy: parametric_accuracy(&self.curve, &self.globals),
        })
    }

    /// `DCM2_newtraph_1D::improve_solution()` (0x747980) of a curve of the types 4 to 6.
    fn improve_solution(&mut self, solver: &mut Newton1d) {
        let (curve, globals) = (self.curve, self.globals);
        improve_curve_solution(self, &curve, &globals, solver);
    }

    /// [`CurveLengthPointData::get_data`] of the curve data `c`.
    fn curve_data_residual(&mut self, c: &CurveData) -> Option<(bool, f64, f64)> {
        Some(match self.get_data(c.t) {
            Some((r, d)) => (true, r, d),
            None => (false, 0.0, 0.0),
        })
    }
}

/// `DCM2_curve_length_points_data` (vtable 0xd97ef8): the interface of the 2-D solve of
/// `DCM2_parametric_curve_length_points` (0x782c10). u is the parameter of the end 0 and v of the end 1, both on
/// the curve (+8 and +16). The fields give their offsets.
#[derive(Clone, Copy, Debug)]
struct CurveLengthPointsData<'a> {
    /// The curve (+8, +16)
    curve: BondGeometry<'a>,
    /// The globals of the curve
    globals: BondGlobals,
    /// The value of the d node (+32)
    value: f64,
}

impl Nr2Interface for CurveLengthPointsData<'_> {
    /// `DCM2_parasolve_NR2D::NR2_data(derivs, u, v)` (0x76e8c0): the curve data at u and at v (the side
    /// `DCM_PN_DEFAULT`), then `DCM2_curve_length_points_data::get_data` (0x76d850): with L the length from u to v
    /// (slot 83), r₁ = L − value and r₂ = 0. ∂r₁/∂u is −|P′(u)| (slot 81), or 1.0 if |P′(u)| is not more than Lg², and
    /// ∂r₁/∂v is |P′(v)|, or 1.0 if Lg² is not less than it. ∂r₂/∂u and ∂r₂/∂v are 1.0. The result is the result of
    /// the length, which writes 0.0 on a failure. O(2^k) in the depth of the halves of the length.
    fn data(&mut self, derivs: &mut Nr2Derivs, u: f64, v: f64) -> bool {
        let _ = parametric_derivatives(&self.curve, u, PN_DEFAULT, &self.globals);
        let _ = parametric_derivatives(&self.curve, v, PN_DEFAULT, &self.globals);
        let length = total_curve_length(&self.curve, &self.globals, u, v);
        let r = length.unwrap_or(0.0) - self.value;
        let view = self.globals.view;
        let su = first_derivative(&self.curve, &view, u, true).length();
        let sv = first_derivative(&self.curve, &view, v, true).length();
        let lg2 = self.globals.accuracy * self.globals.accuracy;
        *derivs = Nr2Derivs {
            r1: r,
            r2: 0.0,
            r1_u: if su <= lg2 { 1.0 } else { -su },
            r1_v: if lg2 < sv { sv } else { 1.0 },
            r2_u: 1.0,
            r2_v: 1.0,
        };
        length.is_some()
    }

    /// `DCM2_curve_length_points_data::NR2_solved(r1, r2)` (0x76d9a0): Lg ≥ |r₁|.
    fn solved(&self, r1: f64, _r2: f64) -> bool {
        self.globals.accuracy >= r1.abs()
    }

    /// `DCM2_curve_length_points_data::NR2_solved_low(r1, r2)` (0x76d9c0): L ≥ |r₁|.
    fn solved_low(&self, r1: f64, _r2: f64) -> bool {
        self.globals.linear >= r1.abs()
    }

    /// `NR2_bounds_u` (0x76eec0): slot 199 of a curve with limits, else the default handler.
    fn bounds_u(&self) -> Option<Nr1Limits> {
        curve_limits(&self.curve).limited.then(|| self.curve.nr1_curve_limits())
    }

    /// `NR2_bounds_v` (0x76ef10): as [`Self::bounds_u`].
    fn bounds_v(&self) -> Option<Nr1Limits> {
        self.bounds_u()
    }

    /// `DCM2_parasolve_NR2D::u_geom`: the curve (+8), with its parametric accuracy.
    fn u_geometry(&self) -> Option<Nr1Geometry> {
        Some(Nr1Geometry {
            kind: self.curve.kind,
            accuracy: parametric_accuracy(&self.curve, &self.globals),
        })
    }

    /// `DCM2_parasolve_NR2D::v_geom`: the curve (+16), as [`Self::u_geometry`].
    fn v_geometry(&self) -> Option<Nr1Geometry> {
        self.u_geometry()
    }
}

impl<F: Application> System<F> {
    /// The help parameter of the end `first` of the curve length d node `d` in a new help point of the curve
    /// (`DCM2_help_point(curve, true)` and `DCM2_dm_help_point(curve, data, first, hp)`, 0x38c5c0): `new_parameter` of
    /// `parameter(true)` of the help object of the end, in the limits of the curve. O(1).
    fn curve_length_end_help(
        &self,
        d: Id<DNode>,
        first: bool,
        curve: &BondGeometry<'_>,
        g: &BondGlobals,
    ) -> HelpParameter {
        let end = self.d_nodes[d].data.parameters[usize::from(!first)]
            .expect("each end of a curve length d node has a help parameter");
        let mut hp = HelpParameter::new(end.help.unmapped);
        hp.new_parameter(end.help.parameter(g.view.state, true), curve_limits(curve), g.epsilon);
        hp
    }

    /// `DCM2_dm_relax_curve_length_parameter(&t, curve, data, first, null)` (0x392c70): the parameter t of the end
    /// `first` of `d` with the other end fixed. The result is the success and t. O(k) in the iterations of the solve.
    ///
    /// 1. The help points of the two ends ([`Self::curve_length_end_help`]), then `DCM2_parametric_curve_length_point`
    ///    (0x77fda0): the 1-D solve (`run_solver` with option 10120 and the mode 0) of [`CurveLengthPointData`] from
    ///    the parameter of the end, with the parameter of the other end and the value of the data. The result goes
    ///    into a new help point (`new_parameter`), else the start parameter.
    /// 2. For a curve of the types of `CSWTCH_600` (a circle, a spline, a conic, 12, 13) or a set (7 thru 9): the
    ///    status 5 of the solve, or a failure, gives the start parameter, else the new parameter. For the other curves:
    ///    a success gives the new parameter, a failure with the status 7 or 8 (a second step past a limit) gives the
    ///    result of the solve, and another failure the start parameter.
    fn relax_curve_length_parameter(&self, d: Id<DNode>, first: bool) -> (bool, f64) {
        let curve_g = self.d_ends(d)[0];
        let curve = self.bond_geometry(curve_g);
        let globals = self.bond_globals();
        let state = globals.view.state;
        let he = self.curve_length_end_help(d, first, &curve, &globals);
        let ho = self.curve_length_end_help(d, !first, &curve, &globals);
        let value = self.d_nodes[d].data.value();
        let start = he.parameter(state, true);
        let mut data = CurveLengthPointData {
            curve,
            globals,
            first,
            other: ho.parameter(state, true),
            value,
        };
        let mut solver = Newton1d::default();
        let (ok, solved) = solver.run_solver(
            &mut data,
            start,
            globals.minimize_help_parameter_change,
            0,
            globals.angular,
            globals.epsilon,
        );
        let mut hn = HelpParameter::new(he.unmapped);
        let t = if ok { solved.unwrap_or(start) } else { start };
        hn.new_parameter(t, curve_limits(&curve), globals.epsilon);
        let new = hn.parameter(state, true);
        let result = if cswtch_600(curve.kind) {
            if solver.status == 5 || !ok { start } else { new }
        } else if ok {
            new
        } else if matches!(solver.status, 7 | 8) {
            solver.result
        } else {
            start
        };
        (ok, result)
    }

    /// `DCM2_dm_relax_curve_length_parameters(&t0, &t1, curve, data, null)` (0x393ef0): the parameters of the two
    /// ends of `d`. The result is the success and the two parameters. O(k) in the iterations of the solve.
    ///
    /// 1. The help points of the end 0 and the end 1, their parameters t0 and t1, then
    ///    `DCM2_parametric_curve_length_points` (0x782c10): the 2-D solve (`run_solver`) of [`CurveLengthPointsData`]
    ///    from (t0, t1). Its result, or the start values for a failure, go into the two help points (`new_parameter`).
    /// 2. A success gives the two new parameters. A failure gives t0 and t1, and for a curve that is not of the types
    ///    of `CSWTCH_600` or a set, an end at a limit of the solve (`hit_maximum`, then `hit_minimum`) takes that limit.
    fn relax_curve_length_parameters(&self, d: Id<DNode>) -> (bool, [f64; 2]) {
        let curve_g = self.d_ends(d)[0];
        let curve = self.bond_geometry(curve_g);
        let globals = self.bond_globals();
        let state = globals.view.state;
        let h0 = self.curve_length_end_help(d, true, &curve, &globals);
        let h1 = self.curve_length_end_help(d, false, &curve, &globals);
        let (t0, t1) = (h0.parameter(state, true), h1.parameter(state, true));
        let mut data = CurveLengthPointsData {
            curve,
            globals,
            value: self.d_nodes[d].data.value(),
        };
        let mut solver = Newton2d::default();
        let solved = solver.run_solver(&mut data, [t0, t1], globals.angular, globals.epsilon);
        if let Some([u, v]) = solved {
            let limits = curve_limits(&curve);
            let mut n0 = HelpParameter::new(h0.unmapped);
            let mut n1 = HelpParameter::new(h1.unmapped);
            n0.new_parameter(u, limits, globals.epsilon);
            n1.new_parameter(v, limits, globals.epsilon);
            return (true, [n0.parameter(state, true), n1.parameter(state, true)]);
        }
        let mut out = [t0, t1];
        if !cswtch_600(curve.kind) {
            let info = RelaxInfo {
                kind: 2,
                status: solver.status,
                result: solver.result,
            };
            let limits = curve_limits(&curve);
            let accuracy = parametric_accuracy(&curve, &globals);
            if info.hit_maximum(limits, accuracy) {
                out[0] = limits.hi;
            } else if info.hit_minimum(limits, accuracy) {
                out[0] = limits.lo;
            }
            if info.hit_maximum(limits, accuracy) {
                out[1] = limits.hi;
            } else if info.hit_minimum(limits, accuracy) {
                out[1] = limits.lo;
            }
        }
        (false, out)
    }

    /// `DCM2_curve_length_d_node::get_help_parameters(&t0, &t1)` (slot 192, 0x2f3e80) of `d`: the parameters of the
    /// end 0 and the end 1, or `None` for a failure. O(k) in the iterations of the relax.
    ///
    /// A locked end (+28 or +32 of its help object is 1) gives its parameter with `DCM2_dim_end::help_parameter`
    /// (0x389800): `parameter(true)` of the help object, and the bit 0 of +36 as the result (the manager globals byte
    /// +146 is 0). Then:
    ///
    /// - No end locked: [`Self::relax_curve_length_parameters`].
    /// - Only the end 1 locked: with its result, [`Self::relax_curve_length_parameter`] of the end 0, else the two.
    /// - Only the end 0 locked: with its result, the relax of the end 1, else the two.
    /// - The two locked: the two results give the two parameters. A result of the end 1 and none of the end 0 give
    ///   the relax of the end 0, a result of the end 0 and none of the end 1 the relax of the end 1, and no result
    ///   the two.
    pub(crate) fn curve_length_help_parameters(&self, d: Id<DNode>) -> Option<[f64; 2]> {
        let (ok, t) = self.curve_length_help_parameters_raw(d);
        ok.then_some(t)
    }

    /// [`Self::curve_length_help_parameters`] with the result and the two parameters that the function writes, also
    /// for a failure (the start parameters of a failed relax, or the parameter of a locked end). O(k) in the
    /// iterations of the relax.
    pub(crate) fn curve_length_help_parameters_raw(&self, d: Id<DNode>) -> (bool, [f64; 2]) {
        let state = self.globals.apply_state;
        let end = |i: usize| {
            self.d_nodes[d].data.parameters[i].expect("each end of a curve length d node has a help parameter")
        };
        let locked = |i: usize| end(i).help.locked();
        let read = |i: usize| (end(i).mask & 1 != 0, end(i).help.parameter(state, true));
        let both = || self.relax_curve_length_parameters(d);
        let mut t = [0.0; 2];
        let (first_ok, second_ok) = match (locked(0), locked(1)) {
            (false, false) => return both(),
            (false, true) => {
                let (ok, t1) = read(1);
                t[1] = t1;
                (false, ok)
            }
            (true, false) => {
                let (ok, t0) = read(0);
                t[0] = t0;
                if !ok {
                    return both();
                }
                (true, false)
            }
            (true, true) => {
                let (ok0, t0) = read(0);
                let (ok1, t1) = read(1);
                t = [t0, t1];
                if ok0 && ok1 {
                    return (true, t);
                }
                (ok0, ok1)
            }
        };
        if first_ok && !second_ok {
            let (ok, t1) = self.relax_curve_length_parameter(d, false);
            t[1] = t1;
            return (ok, t);
        }
        if second_ok {
            let (ok, t0) = self.relax_curve_length_parameter(d, true);
            t[0] = t0;
            return (ok, t);
        }
        both()
    }

    /// `DCM2_idimension_system::last_chance_solve(a1)` (0x63b520) of the partition `p`: `false` for the last commands
    /// 8 and 9, with no option 10030 (`FSOLVE_NON_ALGEBRAIC`), or with a node in the unresolved list (+80). Then the
    /// drags (the last commands 3 and 5) give option 10080 (`last_chance_solve_drag`), and the other commands give
    /// `true` for `a1`, else option 10070 (`last_chance_solve_eval`). The manager is not configuring (slot 21 is the
    /// base function). O(1).
    fn curve_length_last_chance_solve(&self, p: Id<crate::system::Partition>, a1: bool) -> bool {
        /// `FRESOLVE_NOT_CONSISTENT_EVAL`
        const SOLVE_EVAL: i32 = 10070;
        /// `FRESOLVE_NOT_CONSISTENT_DRAG`
        const SOLVE_DRAG: i32 = 10080;
        let partition = &self.partitions[p];
        let options = &self.globals.options;
        if matches!(partition.last_command, 8 | 9)
            || !options.flag(crate::options::keys::SOLVE_NON_ALGEBRAIC)
            || !self.g_lists[partition.unresolved].is_empty()
        {
            return false;
        }
        if matches!(partition.last_command, 3 | 5) {
            return options.flag(SOLVE_DRAG);
        }
        a1 || options.flag(SOLVE_EVAL)
    }

    /// `DCM2_curve_length_solve_object::compute(args)` (slot 185, 0x2f3b80) of the solve object `g`. The result is
    /// `true` if the solve object computes. O(k) in the iterations of the relaxes.
    ///
    /// 1. A root number of −1 gives `true`, and a status that is not 11 gives `false`.
    /// 2. With no `DCM2_curve_length_solver` (+536), with the help objects h0 (end 0) and h1 (end 1): if one of them is
    ///    locked (+28 or +32 is 1), nothing changes here. Else the root number 1 gives h1 its parameter
    ///    (`set_help_parameter`) and the lock +32 = 1, and the root number 0 does the same for h0.
    /// 3. `get_help_parameters(&t0, &t1)` (slot 192, [`Self::curve_length_help_parameters`]). A failure tries
    ///    `last_chance_solve(!normal)` ([`Self::curve_length_last_chance_solve`]): its result `false`, or no lock of
    ///    step 2, gives `false`. Else the lock of step 2 goes (+32 = 0), and a second failure gives `false`.
    /// 4. Each help object that is not locked gets its new parameter (`set_help_parameter`) and the lock +32 = 1.
    /// 5. An incremental compute (byte 2) gives `mark_incremental`. The result is `true`.
    ///
    /// With a solver, the original calls `DCM2_curve_length_solver::solve` (0x328160): its result 1 gives the t
    /// status 2, its result 2 the t status 1, and 0 the result `false`. Then step 5.
    ///
    /// # Panics
    ///
    /// For a solve object with a solver (`solve_dependees`, 0x3279c0, task C.1ph), and for the panics of the relaxes.
    pub(crate) fn curve_length_solve_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        if self.g_nodes[g].root_number == -1 {
            return true;
        }
        if self.s_status(g) != crate::system::resolve::RESOLVED {
            return false;
        }
        assert!(
            !self.curve_length_solve.solvers.contains_key(&g),
            "DCM2_curve_length_solver::solve (0x328160) of a curve length solve object in compute (0x2f3b80) comes \
             with task C.1ph"
        );
        let d = self.curve_length_solve_d_node(g).expect("a curve length solve object");
        let locked = |s: &Self, i: usize| s.d_nodes[d].data.parameters[i].is_some_and(|e| e.help.locked());
        let lock = |s: &mut Self, i: usize, on: bool| {
            if let Some(e) = s.d_nodes[d].data.parameters[i].as_mut() {
                e.help.dword_32 = i32::from(on);
            }
        };
        let state = self.globals.apply_state;
        let parameter = |s: &Self, i: usize| {
            s.d_nodes[d].data.parameters[i]
                .expect("each end of a curve length d node has a help parameter")
                .help
                .parameter(state, true)
        };
        // The end that step 2 locks (v17 of the original selects it), or `None` (v16 is 0).
        let held = if locked(self, 0) || locked(self, 1) {
            None
        } else {
            let i = usize::from(self.g_nodes[g].root_number != 0);
            let t = parameter(self, i);
            self.dim_end_set_help_parameter(d, i, t);
            lock(self, i, true);
            Some(i)
        };
        let mut result = self.curve_length_help_parameters(d);
        if result.is_none() {
            let p = self.partition_of(g);
            if !self.curve_length_last_chance_solve(p, !args.normal_pass) {
                return false;
            }
            let Some(i) = held else {
                return false;
            };
            lock(self, i, false);
            result = self.curve_length_help_parameters(d);
        }
        let Some(t) = result else {
            return false;
        };
        for (i, ti) in t.into_iter().enumerate() {
            if !locked(self, i) {
                self.dim_end_set_help_parameter(d, i, ti);
                lock(self, i, true);
            }
        }
        if args.incremental {
            self.mark_incremental(g);
        }
        true
    }
}
