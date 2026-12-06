//! The non-linear path of the equations (`DCM2_non_linear_equation`, notes section 47): the residual callback, the
//! derivative of a term, the required value from the 1-D Newton solve, and the satisfied test after a solve.
//!
//! The residual callback of the application can read the variables with `DCM_value` (COMSOL does this). The core gives
//! the callback a [`SolveValues`] reader: the values that `DCM_value` gives at that point of the solve.

use dcm_frustum::app::{Application, VariableValues};
use dcm_types::handles;

use super::e_node::{ENode, EType};
use super::newton_1d::{ANGLE_MAX_STEP, Newton1d, Nr1Interface};
use super::nodes::{GNode, VNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The flag bit 2 of the equation object (+20): `DCM2_frustum_wrapper::equation_residual` (0x55ff20) gives
/// `DCM_EQUATION_FAIL` with no callback.
const NO_RESIDUAL: u32 = 4;
/// The `DCM_equation_status` `DCM_EQUATION_FAIL`.
const FAIL: i32 = 1;
/// The `DCM_equation_status` `DCM_EQUATION_OK`.
const OK: i32 = 0;
/// The option 10120 (`DCM_OPVAL_MINIMIZE_HELP_PARAMETER_CHANGE`), which `nl_required_value` gives to `run_solver`.
const MINIMIZE_HELP_PARAMETER_CHANGE: i32 = 10120;
/// The public status 11 (`D_SOLVED`) of an e node.
const D_SOLVED: i32 = 11;
/// The constraint type 25, which `DCM2_variable_g_node::distance_variable` (0xb7d6c0) excludes.
const TYPE_25: i32 = 25;

/// The residual of a result `(success, r)` of the residual of an e node, or `None` for a failure. O(1).
const fn ok_residual((ok, r): (bool, f64)) -> Option<f64> {
    if ok { Some(r) } else { None }
}

/// The values that `DCM_value` gives during a callback of a solve of `system`: [`System::variable_value`] of each
/// public variable.
#[derive(Debug)]
pub struct SolveValues<'a, F> {
    /// The system of the solve
    system: &'a System<F>,
}

impl<'a, F> SolveValues<'a, F> {
    /// Make the reader of the values of `system`.
    #[must_use]
    pub const fn new(system: &'a System<F>) -> Self {
        Self { system }
    }
}

impl<F: Application> VariableValues for SolveValues<'_, F> {
    /// The handle of a node is its slot plus 1 (`super::delete::v_handle`). O(1).
    ///
    /// The application reads the value with the API call `DCM_value`, thus the read is `dimension_system::value`
    /// (0x3a4fb0): it takes one journal line number, and an open journal gets its two lines `DCM_value ( %v )` and
    /// `DCM_value ( %v ) : value` in the lines of the callback. Measured with `gdb` in the api seed 16: each read of
    /// the residual callback of the oracle takes one number (`dimension_system::value` calls `next_line`).
    fn value(&self, v: handles::VNode) -> Option<f64> {
        let s = self.system;
        let pointer = s.app.journal_node_pointer(dcm_types::handles::AnyNode::V(v));
        let mut call = s.app.journaller().call("DCM_value", s.app.journal_system());
        call.line(|l| {
            l.pointer(pointer);
        });
        let value = usize::try_from(v.index())
            .ok()
            .and_then(|index| index.checked_sub(1))
            .and_then(|slot| s.g_nodes.id_at(slot))
            .and_then(|g| s.is_public_variable(g).then(|| s.variable_value(g)));
        call.line(|l| {
            l.pointer(pointer).returning().double(value.unwrap_or(0.0));
        });
        value
    }
}

/// The interface `DCM2_solve_1_var` (vtable 0xd8f508, constructor 0x459cc0) of the 1-D Newton solve of the term of
/// the variable `v` in the e node `e`.
struct Solve1Var<'s, F> {
    /// The system of the solve
    system: &'s mut System<F>,
    /// The e node of the cf node (+24: `actual_e_node` of the cf node +56)
    e: Id<ENode>,
    /// The variable (+16: the g node of the cf node +8)
    v: Id<GNode>,
    /// The tolerance of `NR1_solved` (+32)
    tolerance: f64,
    /// The tolerance of `NR1_solved_low` (+40)
    low: f64,
}

impl<F: Application> Nr1Interface for Solve1Var<'_, F> {
    /// `DCM2_solve_1_var::NR1_data(r, d, x)` (0x458660): slot 35 of the cf node (`set_variable_value`, 0x2d3960, the
    /// slot 369 `set_value(0, 0, x)` of the variable), slot 84 of the e node (`residual(r, 0)`), then slot 30 of the cf
    /// node (`derivative_value(d)`).
    fn data(&mut self, r: &mut f64, d: &mut f64, x: f64) -> bool {
        self.system.public_variable_set_value(self.v, x);
        let (ok, residual) = self.system.e_residual(self.e);
        *r = residual;
        if !ok {
            return false;
        }
        match self.system.cf_derivative_value(self.e, self.v) {
            Some(derivative) => {
                *d = derivative;
                true
            }
            None => false,
        }
    }

    fn solved(&self, r: f64) -> bool {
        self.tolerance > r.abs()
    }

    fn solved_low(&self, r: f64) -> bool {
        self.low > r.abs()
    }

    /// `DCM2_solve_1_var::NR1_max_step` (0x4588b0): π/2 for a variable with the kind 1 (+556, an angle).
    fn max_step(&self) -> Option<f64> {
        (self.system.public_variable(self.v).kind == 1).then_some(ANGLE_MAX_STEP)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_e_node::residual(&r, subdiagram)` (slot 84, 0x459250). The result is the success and the residual. O(t)
    /// in the terms.
    ///
    /// A linear equation (`linear_expression`, slot 155) gives r = (k + offset) + s, with s the sum of x·c + s over
    /// the terms, the newest first. x is the value of the variable in the present state, and c is the cached
    /// coefficient. A non-linear equation gives [`Self::nl_residual`].
    #[must_use]
    pub fn e_residual(&self, e: Id<ENode>) -> (bool, f64) {
        let node = &self.e_nodes[e];
        if node.equation.kind == EType::NON_LINEAR {
            return self.nl_residual(e);
        }
        assert!(
            !node.class.inequality(),
            "the residual of an inequality e node (0x65ae40, 0x65b1a0) comes with task C.1kz"
        );
        let state = self.globals.apply_state;
        let mut sum = 0.0;
        for term in &node.terms {
            let x = self.public_variable(term.variable).value_in(state);
            // The original adds in the sequence (x·c) + s: the same bits as s + (x·c).
            sum += x * term.value;
        }
        (true, (node.equation.constant + node.equation.offset) + sum)
    }

    /// `DCM2_e_node::accuracy_factor()` (0x45a450): the factor of the tolerance of an equation row. O(t) in the terms.
    ///
    /// An equation that is not linear (slot 154) gives 10.0. A linear equation gives `sqrt(a + b)`:
    ///
    /// - a: for each term of the stack (+240), the newest first, p = x·c with the value x of the variable
    ///   (`DCM2_cf_node::variable_value`, slot 32, in the present state) and the cached coefficient c. A p that is not
    ///   0.0 adds 1.0 if |p| < 1.0, else |p| (the sum is `|p| + a`).
    /// - b: k = |constant + offset| (`DCM2_linear_equation::value`, 0x45c860). b is 1.0 if k < 1.0 (thus the sum is
    ///   `a + 1.0`), else k (the sum is `k + a`).
    ///
    /// A NaN p or k is not less than 1.0, thus it adds itself. The square root is `d3u::maths::sqrt`.
    #[must_use]
    pub fn accuracy_factor(&self, e: Id<ENode>) -> f64 {
        let node = &self.e_nodes[e];
        if node.equation.kind != EType::LINEAR {
            return 10.0;
        }
        let state = self.globals.apply_state;
        let mut a = 0.0;
        for term in &node.terms {
            let p = self.public_variable(term.variable).value_in(state) * term.value;
            if p != 0.0 {
                a = if p.abs() < 1.0 { a + 1.0 } else { p.abs() + a };
            }
        }
        let k = (node.equation.constant + node.equation.offset).abs();
        let sum = if k < 1.0 { a + 1.0 } else { k + a };
        d3u::maths::sqrt(sum)
    }

    /// `DCM2_e_node::solve_to_machine()` (0x45a370): `true` if the equation row uses the second tolerance. O(t).
    ///
    /// The byte +288 of the e node is 0 (the constructor writes it, and the port has no other write). An e node with
    /// no term gives `false`, and an equation that is not linear (slot 154) gives `false`. A linear equation gives
    /// `true` if each term is a variable g node (slot 310, `variable_g`) whose byte +552 is clear
    /// ([`Self::variable_resolution_byte`]). A distance variable (a public variable of a DISTANCE, for example) has the
    /// byte 1, thus its equation uses the first tolerance (measured with `gdb` in the API model of the seed 2612, size
    /// 30: the two variables of the equation have the byte 1, and `check_convergence` accepts the residual 9.48e-11
    /// with L = 1e-10).
    #[must_use]
    pub fn solve_to_machine(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        !node.terms.is_empty()
            && node.equation.kind == EType::LINEAR
            && node
                .terms
                .iter()
                .all(|term| self.is_variable_g(term.variable) && !self.variable_resolution_byte(term.variable))
    }

    /// `DCM2_non_linear_equation::residual(&r)` (0x45c9c0) with `DCM2_frustum_wrapper::equation_residual` (0x55ff20).
    /// The result is the success and the residual. O(1) and the callback.
    ///
    /// The flag bit 2 of the equation gives `DCM_EQUATION_FAIL` with no callback. Else the callback
    /// `equation_residual` gets the reader [`SolveValues`]. `DCM_EQUATION_FAIL` gives r = 1.0 and `false`. A
    /// different status gives r + offset (+24) and `true`.
    #[must_use]
    pub fn nl_residual(&self, e: Id<ENode>) -> (bool, f64) {
        if let Some(d) = self.arc_length_of_e(e) {
            return (true, self.arc_length_residual(d));
        }
        let equation = self.e_nodes[e].equation;
        let (status, r) = if equation.flags & NO_RESIDUAL == 0 {
            let (status, r) = self.app.equation_residual(equation.app, &SolveValues::new(self));
            (status.0, r)
        } else {
            (FAIL, 0.0)
        };
        if status == FAIL {
            return (false, 1.0);
        }
        (true, r + equation.offset)
    }

    /// `DCM2_cf_node::derivative_value(&d)` (slot 30, 0x2d4eb0) of the term of the variable `v` in the e node `e`. The
    /// result is the derivative, or `None` for a failure. O(t) in the terms.
    ///
    /// - The term of the variable of a p node is a `DCM2_cfp_node`: [`Self::cfp_derivative_value`].
    /// - A linear expression (`linear_expression`, slot 155) gives the coefficient of the term (+16,
    ///   `DCM2_equation_coefficient::value` 0x45d470).
    /// - Else, for a variable that is not a system geometry (`DCM2_g_node::system(false)`) in an e node that is not a
    ///   system e node, `DCM2_equation_coefficient::derivative(&d, var, false)` (0x45d510) calls
    ///   `equation_derivative_value(e, v, c)` (frustum slot 568). `DCM_EQUATION_OK` gives the derivative.
    ///
    /// # Panics
    ///
    /// If the callback does not give `DCM_EQUATION_OK`: the finite difference of the residual (`step_in_variable`,
    /// 0x2d4090) comes with task B.2 (the finite difference of a non-linear term). Also for the panics of
    /// [`Self::cfp_derivative_value`].
    #[must_use]
    pub fn cf_derivative_value(&mut self, e: Id<ENode>, v: Id<GNode>) -> Option<f64> {
        if self.is_var_para_variable(v) {
            return self.cfp_derivative_value(e, v);
        }
        let node = &self.e_nodes[e];
        let term = node
            .terms
            .iter()
            .find(|term| term.variable == v)
            .expect("the variable is a term of the e node");
        if node.equation.kind != EType::NON_LINEAR {
            return Some(term.value);
        }
        if let Some(d) = self.arc_length_of_e(e) {
            return Some(self.arc_length_derivative(d, v));
        }
        // A public variable and an e node of the application are not system nodes: they have the application
        // frustum.
        let (status, d) = self
            .app
            .equation_derivative_value(node.app(), self.geometry(v).app, term.app);
        assert!(
            status.0 == OK,
            "the finite difference of DCM2_cf_node::derivative_value (0x2d4eb0) comes with task B.2 (the finite \
             difference of a non-linear term)"
        );
        Some(d)
    }

    /// `DCM2_cfp_node::derivative_value(&d)` (slot 30, 0x2d4a10) of the term of the variable `v` of a p node P in the e
    /// node `e`: a central finite difference of the residual (slot 84 of the e node, [`Self::e_residual`]) with steps
    /// of the variable. The result is the derivative, or `None` for a failure. O(t) in the terms, with three or four
    /// residual callbacks.
    ///
    /// C is the curve of P (`DCM2_p_node::parametric`, the cfp node +96 is its geometry), and x is the value of `v`
    /// (`DCM2_variable_g_node::value`, read again before each step).
    ///
    /// 1. A variable of the application (its geometry has a frustum pointer) on a curve with `requires_parameter`
    ///    (slot 84: the types 4, 5, 6, 20, and 21, or a curve with an extension) asks the application first
    ///    (`DCM2_equation_coefficient::derivative`). The variable of a p node has no frustum pointer in the port.
    /// 2. The limits of C (slot 66, `parametric_limits(&hi, &lo)`).
    /// 3. The step h = `maxsd(√a, |x|·√a)` with a the parametric accuracy of C (slot 187, +440, from the inline
    ///    `DCM2_cfp_node::step_in_variable`, 0x2d4160).
    /// 4. x + h (`set_value`, [`Self::public_variable_set_value`]), then r1. With limits and a value of `v` out of
    ///    [lo, hi], r1 fails with no callback. Then x − 2h (the step `h·−2`), r2 in the same way, and x + h again.
    /// 5. With r1 and r2: the derivative is `−(r1 − r2)/(h·−2)` if the tolerance T is not more than |r2 − r1|, else
    ///    0.0. T is the linear accuracy of the g2 globals (+88 of the g2 globals of the global data of the cf node),
    ///    or the relative resolution (manager globals +104) for an angle equation (slot 153). Else r0 is the residual at the value of step 4: with r1 and r0 the derivative is `(r1 −
    ///    r0)/h`, with r0 and r2 `(r0 − r2)/h`, and else the result is a failure.
    ///
    /// # Panics
    ///
    /// For step 1 with a variable of the application (task B.2, part p), and for the panics of
    /// [`Self::help_parameter_limits`] and of the residual.
    pub fn cfp_derivative_value(&mut self, e: Id<ENode>, v: Id<GNode>) -> Option<f64> {
        let Some(VNode::D(d)) = self.public_variable(v).dimension else {
            unreachable!("the variable of a p node has its d node");
        };
        let p = self
            .var_para_pnode(d)
            .expect("the d node of the variable of a p node has its p node");
        let curve = self.bonds[self.p_nodes.nodes[p].bond].g_node;
        let kind = u32::try_from(self.geometry(curve).kind.0).unwrap_or(u32::MAX);
        let requires_parameter = kind <= 21 && (0x34_0070 >> kind) & 1 != 0;
        assert!(
            self.geometry(v).app.is_null() || !requires_parameter,
            "DCM2_equation_coefficient::derivative (0x45d510) of DCM2_cfp_node::derivative_value (0x2d4a10) of a \
             variable of the application comes with task B.2 (part p, the p nodes on curves)"
        );
        let limits = self.help_parameter_limits(curve, "DCM2_cfp_node::derivative_value (0x2d4a10)");
        let r = self.globals.resolutions;
        let root = d3u::maths::sqrt(limits.accuracy(r.relative));
        let h = crate::branch::maxsd(root, self.variable_value(v).abs() * root);
        // `comisd` with `jnb` (0x2d4d78 and 0x2d4e3e): a NaN value is out of the limits.
        let out_of_limits = |s: &Self| {
            let x = s.variable_value(v);
            let inside = x >= limits.lo && limits.hi >= x;
            limits.limited && !inside
        };
        let step = |s: &mut Self, delta: f64| {
            let x = s.variable_value(v);
            s.public_variable_set_value(v, x + delta);
        };
        step(self, h);
        let r1 = if out_of_limits(self) {
            None
        } else {
            ok_residual(self.e_residual(e))
        };
        let minus_two_h = h * -2.0;
        step(self, minus_two_h);
        let r2 = if out_of_limits(self) {
            None
        } else {
            ok_residual(self.e_residual(e))
        };
        step(self, h);
        if let (Some(r1), Some(r2)) = (r1, r2) {
            // 0x2d4c6b: the linear accuracy of the g2 globals (+256 of the global data +56, then +88).
            let tolerance = if self.angle_equation(e) {
                r.relative
            } else {
                self.globals.linear_accuracy
            };
            // `comisd T, |r2 − r1|` with `jbe` (0x2d4cbf): a NaN difference gives the quotient.
            return Some(if crate::branch::jbe(tolerance, (r2 - r1).abs()) {
                -(r1 - r2) / minus_two_h
            } else {
                0.0
            });
        }
        let r0 = ok_residual(self.e_residual(e))?;
        match (r1, r2) {
            (Some(r1), _) => Some((r1 - r0) / h),
            (None, Some(r2)) => Some((r0 - r2) / h),
            (None, None) => None,
        }
    }

    /// `DCM2_cf_node::thresholds(&low, &tolerance)` (0x2d41e0) of the cf node of a variable: the low tolerance (+40 of
    /// the solver interface) and the tolerance (+32). O(1).
    ///
    /// A distance variable (`DCM2_variable_g_node::distance_variable`, 0xb7d6c0) gives the linear resolution
    /// (manager globals +88) and the linear accuracy (g2 globals +88). A different variable gives the angular
    /// resolution (+96) and the relative resolution (+104).
    #[must_use]
    pub fn cf_thresholds(&self, v: Id<GNode>) -> (f64, f64) {
        let r = &self.globals.resolutions;
        if self.public_distance_variable(v) {
            (r.linear, self.globals.linear_accuracy)
        } else {
            (r.angular, r.relative)
        }
    }

    /// `DCM2_variable_g_node::distance_variable()` (0xb7d6c0) of the public variable `v`, which `initialise` (0xb7f7f0)
    /// also writes into the byte +552: a variable of a d node that is not an angle and not of the type 25. O(1).
    #[must_use]
    pub(crate) fn public_distance_variable(&self, v: Id<GNode>) -> bool {
        let data = self.public_variable(v);
        match data.dimension {
            Some(VNode::D(d)) => data.kind == 0 && self.d_nodes[d].kind.0 != TYPE_25,
            _ => false,
        }
    }

    /// `DCM2_e_node::nl_required_value(cf, &value)` (0x45b7d0): the value of the variable `v` that gives the residual 0
    /// of the non-linear e node `e`, or `None` if the 1-D Newton solve fails. O(k) in the iterations of the solve.
    ///
    /// 1. The interface `DCM2_solve_1_var` with the thresholds of the cf node ([`Self::cf_thresholds`]).
    /// 2. The start value is the value of the variable in the present state (slot 32 of the cf node).
    /// 3. `DCM2_newtraph_1D::run_solver(&value, x, option 10120, mg, g2, 0)`: refer to [`Newton1d::run_solver`].
    pub fn nl_required_value(&mut self, e: Id<ENode>, v: Id<GNode>) -> Option<f64> {
        let (low, tolerance) = self.cf_thresholds(v);
        let x = self.public_variable(v).value_in(self.globals.apply_state);
        let a3 = self.globals.options.flag(MINIMIZE_HELP_PARAMETER_CHANGE);
        let (angular, relative) = (self.globals.resolutions.angular, self.globals.resolutions.relative);
        let mut si = Solve1Var {
            system: self,
            e,
            v,
            tolerance,
            low,
        };
        let (ok, value) = Newton1d::default().run_solver(&mut si, x, a3, 0, angular, relative);
        if ok { value } else { None }
    }

    /// `DCM2_e_node::satisfied(0, 0, 0)` (slot 107, 0x45b5f0) of an e node that is not an angle equation: `true` if the
    /// linear resolution (manager globals +88) is more than |0.0 − r|, with r the residual of slot 83 (`residual(0)`,
    /// 0x458120). O(t) in the terms.
    ///
    /// `verify_transform_substitutions` and `clear_transform_substitutions` have no state in the port. The slot of a
    /// `DCM2_inequality_e_node` is [`Self::inequality_satisfied`] (0x65b630).
    ///
    /// # Panics
    ///
    /// For a linear equation with a variable of an angle: `angle_equation` (0x458c70) and
    /// `minimum_residual_in_angle_equation` (0x45ad60) come with task B.2 (angle equations). The slot of a linear
    /// inequality is [`Self::linear_inequality_satisfied`] (0x65b120).
    #[must_use]
    pub fn e_node_satisfied(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        match node.class {
            // Slot 107 of a `DCM2_inequality_e_node` (0x65b630): the bounds with the threshold.
            super::e_node::EClass::Inequality => return self.inequality_satisfied(e),
            super::e_node::EClass::LinearInequality => return self.linear_inequality_satisfied(e),
            super::e_node::EClass::Equation => {}
        }
        assert!(
            node.equation.kind == EType::NON_LINEAR
                || node
                    .terms
                    .iter()
                    .all(|term| self.public_variable(term.variable).kind != 1),
            "DCM2_e_node::angle_equation (0x458c70) in DCM2_e_node::satisfied comes with task B.2 (angle equations)"
        );
        let (_, r) = self.e_residual(e);
        self.globals.resolutions.linear > (0.0 - r).abs()
    }

    /// The e node loop of `DCM2_idimension_system::post_solve_satisfied` (0x63b640, the decompiled lines 229 thru 264):
    /// each e node of the e node list (+184) with the public status (+216) 11 gets [`Self::e_node_satisfied`], from the
    /// head. The result is `false` if an e node is not satisfied. O(e·t), plus the walks of `not_changed`.
    ///
    /// An e node that is not satisfied gives the outcome `DCM_M_AND_E_FAILED` (if the caller asks for an outcome).
    /// Then, if its stack (+240) has a term, slot 72 of the g node of the newest term (the top of the stack, index 0)
    /// runs: `not_changed(g, true, null, false, null)` ([`Self::not_changed`]). Then slot 30 of the e node
    /// (`set_worse_status(8)`, [`Self::set_worse_e_status`]).
    pub fn post_solve_satisfied_equations(&mut self, p: Id<Partition>) -> bool {
        const NOT_SATISFIED: i32 = 8;
        let Some(list) = self.partitions[p].equations else {
            return true;
        };
        let mut result = true;
        for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
            if self.e_nodes[e].status != D_SOLVED || self.e_node_satisfied(e) {
                continue;
            }
            if self.post_solve_outcome.is_some() {
                self.post_solve_outcome = Some(dcm_types::enums::MAndEOutcome::Failed);
            }
            if let Some(term) = self.e_nodes[e].terms.first() {
                let g = term.variable;
                self.not_changed(g, true, None, false, None);
            }
            result = false;
            let _ = self.set_worse_e_status(e, NOT_SATISFIED);
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::SolvingMode;
    use dcm_types::handles::AnyNode;

    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::delete::v_handle;
    use crate::system::test_app::TestApp;

    /// The non-linear part of `e2_comsol`: the free variable 5 (start value 2) and the equation 9 (w − 4 = 0, the term
    /// 10 with the coefficient 1).
    fn system() -> (System<TestApp>, Id<GNode>, Id<ENode>) {
        let mut app = TestApp::default();
        app.variables.borrow_mut().insert(5, 2.0);
        app.equations.insert(9, (1, -4.0));
        app.coefficients.insert(10, 1.0);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let v = s.add_free_variable(AppPtr::from_addr(5));
        let e = s.add_equation(AppPtr::from_addr(9)).expect("a non-linear equation");
        assert_eq!(s.add_term(AppPtr::from_addr(10), e, v), 1);
        let AnyNode::V(handle) = v_handle(v) else {
            panic!("a variable has a v handle")
        };
        s.app.residual_terms.insert(9, vec![(handle, 1.0)]);
        // A solve uses the g2 globals of the partition of its nodes, and `DCM_value` reads the apply state there.
        let p = s.partition_of(v);
        s.use_g2(p);
        let _ = s.app.take_log();
        (s, v, e)
    }

    #[test]
    fn the_residual_reads_the_value_of_the_present_state_and_the_flag_bit_2_fails_with_no_callback() {
        let (mut s, v, e) = system();
        s.globals.apply_state = ApplyState(5);
        s.public_variable_set_value(v, 2.5);
        assert_eq!(s.e_residual(e), (true, -1.5));
        assert_eq!(s.app.take_log(), vec!["equation_residual(9) = -1.5"]);
        // The reader gives no value for a handle that is not a variable.
        assert_eq!(
            SolveValues::new(&s).value(handles::VNode::new(99).expect("not 0")),
            None
        );
        s.e_nodes[e].equation.flags |= NO_RESIDUAL;
        assert_eq!(s.e_residual(e), (false, 1.0));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_derivative_of_a_non_linear_term_is_the_callback_and_the_thresholds_of_a_free_variable() {
        let (mut s, v, e) = system();
        assert_eq!(s.cf_derivative_value(e, v), Some(1.0));
        assert_eq!(
            s.app.take_log(),
            vec!["equation_derivative_value(9, 5, 10) = Some(1.0)"]
        );
        let r = s.globals.resolutions;
        assert_eq!(s.cf_thresholds(v), (r.angular, r.relative));
    }

    #[test]
    #[should_panic(expected = "the finite difference of DCM2_cf_node::derivative_value (0x2d4eb0)")]
    fn a_failed_derivative_stops_at_the_finite_difference() {
        let (mut s, v, e) = system();
        s.app.coefficients.clear();
        let _ = s.cf_derivative_value(e, v);
    }

    #[test]
    fn the_required_value_is_the_newton_solve_and_the_solve_satisfies_the_equation() {
        let (mut s, v, e) = system();
        s.globals.apply_state = ApplyState(4);
        s.public_variable_set_value(v, 2.0);
        assert_eq!(s.required_value(e, v), Some(4.0));
        let residuals: Vec<String> = s
            .app
            .take_log()
            .into_iter()
            .filter(|l| l.starts_with("equation_residual"))
            .collect();
        assert_eq!(
            residuals,
            vec![
                "equation_residual(9) = -2",
                "equation_residual(9) = -2.000000000000002",
                "equation_residual(9) = 0"
            ]
        );
        assert!(s.e_node_satisfied(e));
        let _ = s.app.take_log();
        s.e_nodes[e].status = D_SOLVED;
        let p = s.partition_of_e(e);
        s.post_solve_satisfied_equations(p);
        assert_eq!(s.app.take_log(), vec!["equation_residual(9) = 0"]);
    }

    #[test]
    fn a_solve_gives_the_value_of_the_root_and_dcm_value_reads_it_after_the_output() {
        let (mut s, v, e) = system();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let log = s.app.take_log();
        assert!(log.contains(&"variable_new_value(4, 5)".to_owned()), "{log:?}");
        assert_eq!((s.variable_value(v), s.status_v(v), s.status_e(e)), (4.0, 10, 11));
        // The resolve of a variable of a non-linear equation clears the byte +128 (`set_undo_for_dynamic`).
        assert!(!s.public_variable(v).undo_for_dynamic);
        // The erase of the e node takes its term from the variable. Then the variable has no term, and its erase sends
        // the node type 4.
        let p = s.partition_of_e(e);
        s.erase_e(e);
        assert_eq!(s.app.take_log(), vec!["erased_node(3, 9)"]);
        assert!(s.public_variable(v).equations.is_empty() && !s.e_nodes.contains(e));
        assert_eq!(s.partitions[p].changed_status, 4);
        s.erase_v(v);
        assert_eq!(s.app.take_log(), vec!["erased_node(4, 5)"]);
        assert!(!s.g_nodes.contains(v));
    }

    /// The erase of a variable with a term: the variable is not isolated, the e node loses the term
    /// (`DCM2_e_node::remove_reference`, 0x458e00), and the variable sends `erased_node(4)`.
    #[test]
    fn the_erase_of_a_variable_with_a_term_removes_the_term() {
        let (mut s, v, e) = system();
        let _ = s.app.take_log();
        s.erase_v(v);
        assert_eq!(s.app.take_log(), vec!["erased_node(4, 5)"]);
        assert!(!s.g_nodes.contains(v));
        assert!(s.e_nodes[e].terms.is_empty());
    }
}
