//! The solve of a public variable (`DCM2_variable_g_node`, notes section 47) and of its linear equations: the
//! balance, the resolve stage, the compute, and the jiggle.
//!
//! A linear equation with one unknown variable is constructive (notes section 47.6): the variable resolves at a level
//! of the walk, and its compute gets the value from `DCM2_e_node::required_value` (0x45b8f0). A non-linear equation
//! with one unknown variable gets the value from the 1-D Newton solve: refer to `super::nl_equation` and
//! `super::newton_1d`.

use dcm_frustum::app::Application;

use super::e_node::{ENode, EType};
use super::jiggle::{Jiggler, PerturbationGenerator};
use super::nodes::{DNode, FixedState, GNode, RNode, VNode};
use super::{Partition, System};
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::TStatus;
use crate::resolve::s_index::{SIndex, SIndexCase};

/// The internal status 11 (`RESOLVED`).
const RESOLVED: i32 = 11;
/// The internal status 13, which `DCM2_variable_g_node::restore_graph` writes after a compute.
const UNDER_DEF: i32 = 13;
/// The internal status 1 (`UNRESOLVED`), which `DCM2_v_node::initialise` (0xb85c00) writes.
const UNRESOLVED: i32 = 1;
/// The internal status 2 of an s node, which `resolvable` refuses.
const STATUS_2: i32 = 2;
/// The constraint types of `DCM2_d_node::dependee` (0x7952b0) after 24: the bits of the type − 24.
const DEPENDEE_TYPES: u64 = 0x400_8000_0001;
/// The constraint type 46 of the test of `mark_resolved` (0xb7c840).
const TYPE_46: i32 = 46;

/// One cf node of the cf list (+344) of a public variable: the term of an e node, or the cf node of the d node of a
/// dimension variable (+528).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Cf {
    /// The term of the e node
    Equation(Id<ENode>),
    /// The cf node of the d node (d node +128)
    Dimension(Id<DNode>),
    /// The cf node of the r node of a variable from `DCM_add_vr` (r node +128)
    Radius(Id<RNode>),
}

impl<F: Application> System<F> {
    /// The active cf nodes of the cf list (+344) of a public variable, from the head. The count of the list (+16) is
    /// the count of the active cf nodes, because `DCM2_ap_node::passify` (0x61da80) moves a cf node to the tail.
    /// Refer to [`Self::public_cf_list`]. O(t log t).
    #[must_use]
    pub fn active_cfs(&self, v: Id<GNode>) -> Vec<Cf> {
        self.public_cf_list(v)
            .into_iter()
            .filter_map(|(cf, passive)| (!passive).then_some(cf))
            .collect()
    }

    /// The cf list (+344) of the public variable `v` from the head: each cf node with its passive dword (+52). O(t log
    /// t) in the cf nodes.
    ///
    /// The constructor of a cf node (`DCM2_node::DCM2_node`, 0x730330, with no node to insert before) and
    /// `DCM2_ap_node::activate` (0x61dab0, `move_to_head`) put the cf node at the head. `DCM2_ap_node::passify`
    /// (0x61da80, `move_to_tail`) puts it at the tail. Each of these moves takes the next value of the clock of the
    /// list ([`super::variables::PublicVariable::cf_clock`]). Thus the list holds the active cf nodes, the last move
    /// first, and then the passive cf nodes, the last move last. The cf node of the d node of a dimension variable has
    /// the first value, because the constructor (0xb7db30) makes it first.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 659: after the d node of the variable became passive
    /// and active again, the cf node of the d node is before the cf node of the e node. Thus the walk of
    /// `collect_members` (0xabdff0) pushes the e node last, and the equation row is the first row of the list +304.
    ///
    /// # Panics
    ///
    /// If `v` is not a public variable.
    #[must_use]
    pub fn public_cf_list(&self, v: Id<GNode>) -> Vec<(Cf, bool)> {
        let data = self.public_variable(v);
        let mut all: Vec<(u64, Cf, bool)> = data
            .equations
            .iter()
            .map(|&e| {
                let term = self.term_of(e, v);
                (term.cf_stamp, Cf::Equation(e), term.passive)
            })
            .collect();
        match data.dimension {
            Some(VNode::D(d)) => all.push((data.dimension_stamp, Cf::Dimension(d), data.dimension_passive)),
            Some(VNode::R(r)) => all.push((data.dimension_stamp, Cf::Radius(r), data.dimension_passive)),
            None => {}
        }
        // The sorts are stable: equal clock values keep the sequence of the terms (the newest first) and then the d
        // node.
        let (mut active, mut passive): (Vec<_>, Vec<_>) = all.into_iter().partition(|&(_, _, p)| !p);
        active.sort_by_key(|&(stamp, _, _)| std::cmp::Reverse(stamp));
        passive.sort_by_key(|&(stamp, _, _)| stamp);
        active
            .into_iter()
            .chain(passive)
            .map(|(_, cf, passive)| (cf, passive))
            .collect()
    }

    /// The term of the variable `v` in the stack of `e`. O(t).
    ///
    /// # Panics
    ///
    /// If `v` is not a term of `e`.
    pub(crate) fn term_of(&self, e: Id<ENode>, v: Id<GNode>) -> &super::e_node::Term {
        self.e_nodes[e]
            .terms
            .iter()
            .find(|term| term.variable == v)
            .expect("the variable is a term of the e node")
    }

    /// `DCM2_d_node::free_subgraph` (slot 61, 0x400cc0) for a d node with a public variable: with the internal status
    /// 11, `DCM2_ap_node::passify` of the cf node (+128). O(1).
    pub(crate) fn free_subgraph_variable(&mut self, d: Id<DNode>) {
        let Some(&v) = self.dimension_variables.get(&d) else {
            return;
        };
        if self.d_status(d) == RESOLVED {
            self.set_dimension_cf_passive(v, true);
        }
    }

    /// `DCM2_d_node::move_dependent(U)` (slot 63, 0x400c20) for a d node with a public variable: a variable that is
    /// not `RESOLVED` gets `move_now_resolvable_to_unknown_list` (slot 177). O(t).
    pub(crate) fn move_dependent_variable(&mut self, p: Id<Partition>, d: Id<DNode>, unknown: Id<NodeList<GNode>>) {
        let Some(&v) = self.dimension_variables.get(&d) else {
            return;
        };
        if self.s_status(v) != RESOLVED {
            self.move_now_resolvable_to_unknown_list(p, v, unknown);
        }
    }

    /// `DCM2_variable_g_node::resolvable(alt, stack, want, stack2)` (slot 165, 0xb7c6c0). The result is 4 if the
    /// variable has one active cf node or none, else 0. O(t).
    ///
    /// The status 2 gives 0. A result other than 0 of `DCM2_g_node::resolvable_within_spline_set` (0x907ea0,
    /// [`Self::variable_resolvable_within_spline_set`]) gives 25. An active bond gives 0. With the manager globals
    /// byte +252 and option 10420, the original counts the active cf nodes with
    /// `n_active_coefficients_collapsing_inequalities` (0xb7c610, [`Self::n_active_collapsing_inequalities`]), else
    /// it takes the count +16 of the cf list. A fixed variable (+140 = 0) with an active cf node gives 0.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::variable_resolvable_within_spline_set`].
    #[must_use]
    pub fn public_variable_resolvable(&self, v: Id<GNode>) -> i32 {
        if self.s_status(v) == STATUS_2 {
            return 0;
        }
        if self.variable_resolvable_within_spline_set(v) != 0 {
            return 25;
        }
        if self.g_nodes[v].bond_counts.0[0] > 0 {
            return 0;
        }
        let active = self.n_active_coefficients_for_resolving(v);
        if active > 1 || (self.g_nodes[v].fixed == FixedState::FIXED && active > 0) {
            return 0;
        }
        4
    }

    /// `DCM2_g_node::resolvable_within_spline_set(&g, stack)` (0x907ea0) of the variable `v`. O(b) in the bonds of
    /// `v`, plus the cf nodes.
    ///
    /// The node S is the dependent of the d node of the one active bond of `v` (`DCM2_d_node::dependent`, 0x795270)
    /// if the geometry of `v` has the type 13 or 1, `v` has one active bond and no active cf node
    /// (`n_active_cf`, 0x60e660), and that d node has the type 15 or 24. Else S is `v`. Then the static
    /// `resolvable_within_spline_set(v, S, stack, null)` (0x906ec0) gives 0 at once if slot 52 of the node data of S
    /// (`an_interp_dependent_spline`, 0x3125b0 and 0x987ed0) is false: only a spline with the dependence
    /// `DCM_BS_DEPENDENCE_INTERP` (+40 = 1) goes on.
    ///
    /// Measured with `gdb` in the API session of the seed 4 (size 30): 26 calls from `DCM2_variable_g_node::resolvable`
    /// (0xb7c6c0), 8 of them for a variable with an active bond. Each S is the variable (the type 13), with the slot
    /// 0x3125b0, and each result is 0.
    ///
    /// # Panics
    ///
    /// For an interpolation dependent spline S: the walk of its spline derivative d nodes (0x906ec0) comes with task
    /// B.3.
    #[must_use]
    pub fn variable_resolvable_within_spline_set(&self, v: Id<GNode>) -> i32 {
        let kind = self.geometry(v).kind.0;
        let active = usize::try_from(self.g_nodes[v].bond_counts.0[0]).unwrap_or(0);
        let mut s = v;
        if (kind == 13 || kind == 1) && active == 1 && self.n_active_cf(v) == 0 {
            let head = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[v].bonds)[0];
            let d = self.bonds[head].d_node;
            if matches!(self.d_nodes[d].kind.0, 15 | 24)
                && let Some(dependent) = self.d_dependent(d)
            {
                s = dependent;
            }
        }
        let interp_dependent = self.geometry(s).kind == GeometryKind::SPLINE && self.spline(s).dependence == 1;
        assert!(
            !interp_dependent,
            "resolvable_within_spline_set (0x906ec0) of an interpolation dependent spline comes with task B.3"
        );
        0
    }

    /// `DCM2_variable_g_node::n_active_coefficients_for_resolving()` (0xb7c7b0) of the public variable `v`: with the
    /// manager globals byte +252 and option 10420, [`Self::n_active_collapsing_inequalities`] (0xb7c610), else the
    /// count +16 of the cf list (+344). O(t).
    #[must_use]
    pub fn n_active_coefficients_for_resolving(&self, v: Id<GNode>) -> usize {
        if self.linear_inequalities_analytical() {
            self.n_active_collapsing_inequalities(v)
        } else {
            self.active_cfs(v).len()
        }
    }

    /// `DCM2_variable_g_node::mark_resolved(alt, want, prune)` (slot 178, 0xb7c840). The result is the level. O(t).
    ///
    /// With the code 4 of [`Self::public_variable_resolvable`], the resolvable type (+288) becomes 4. No active cf
    /// node gives the level 1 and the s index case 4. Else the head of the active cf list gives the level, and
    /// `set_s_index()` runs ([`Self::public_variable_s_index`]):
    ///
    /// - a linear inequality (slot 155, `linear_expression`, and slot 160, `inequality`) gives 2. Else an e node with
    ///   the bit 0 of +228 gives 0: `mark_dependents` of the two inequality e nodes (0x65afb0 and 0x65b030) sets the
    ///   bit, and `propagate_depends_on_inequality` (0xb7f250) gives it to each e node that shares a variable with
    ///   them. Measured with `gdb` in the ineq session 483: the variable 6 of a linear equation with the variable of
    ///   an inequality gives 0, and the numeric subdiagram of the inequality variable has the variable 6 as a member.
    ///   Else a linear equation gives 3, and a non-linear equation 2.
    /// - a d node gives 3, unless the variable is the dependee of the d node ([`Self::d_dependee`]), or the d node is
    ///   a DISTANCE with a type 46 partner ([`Self::distance_has_type_46_partner`]). These two cases give 0 with no s
    ///   index and no resolvable type. Measured in `x2_comsol_params` (step 130): the DISTANCE 47 gives 3.
    ///
    /// # Panics
    ///
    /// For a `DCM2_e_node` with an inequality equation object and no bit 0 of +228 at the head (task B.2
    /// inequalities).
    pub fn public_variable_mark_resolved(&mut self, v: Id<GNode>) -> i32 {
        if self.public_variable_resolvable(v) == 0 {
            return 0;
        }
        let head = self.active_cfs(v).first().copied();
        let level = match head {
            None => {
                self.g_nodes[v].resolvable_type = 4;
                let s = SIndex::new(SIndexCase(4));
                self.write_s_index(v, s);
                return 1;
            }
            Some(Cf::Dimension(d)) => {
                if self.d_dependee(d) == Some(v) || self.distance_has_type_46_partner(d) {
                    return 0;
                }
                3
            }
            // Slot 3 (`a_d_node`) of an r node is false: the level 3 with no test.
            Some(Cf::Radius(_)) => 3,
            Some(Cf::Equation(e)) => {
                let node = &self.e_nodes[e];
                let kind = node.equation.kind;
                // Slot 155 (`linear_expression`, 0x458170) is slot 7 of the equation object: 1 for a linear equation
                // and for a `DCM2_linear_inequality` (0x45d950). `DCM2_inequality` has the base function
                // (0x45d770), which gives its `linear_equation`, 0.
                let linear_expression = matches!(
                    kind,
                    EType::LINEAR | EType::RIGID_LINEAR | EType::RIGID_LINEAR_INEQUALITY
                );
                // Decompiled lines 176 to 180: slot 155 (`linear_expression`) and slot 160 (`inequality`) of the e
                // node give the level 2, before the test of the bit 0 of +228.
                if linear_expression && node.class.inequality() {
                    self.set_s_index(v);
                    self.g_nodes[v].resolvable_type = 4;
                    return 2;
                }
                if node.depends_on_inequality {
                    return 0;
                }
                assert!(
                    !matches!(kind, EType::INEQUALITY | EType::RIGID_LINEAR_INEQUALITY),
                    "an inequality equation object of a DCM2_e_node in DCM2_variable_g_node::mark_resolved \
                     (0xb7c840) comes with task B.2 (inequalities)"
                );
                // Slot 154 (`linear_equation`) plus 2. Slot 154 of an inequality e node class gives 0.
                if matches!(kind, EType::LINEAR | EType::RIGID_LINEAR) {
                    3
                } else {
                    2
                }
            }
        };
        self.set_s_index(v);
        self.g_nodes[v].resolvable_type = 4;
        level
    }

    /// `DCM2_d_node::dependee()` (0x7952b0): the g node of the second bond (+120, then +64) for the type 15 and for the
    /// types 24, 55, and 66 (the bits of 0x40080000001 at the type − 24), else `None` (a null pointer). O(1).
    #[must_use]
    pub fn d_dependee(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        has_dependee(self.d_nodes[d].kind.0).then(|| self.bonds[self.d_nodes[d].bonds[1]].g_node)
    }

    /// The type 46 test of `DCM2_variable_g_node::mark_resolved` (0xb7c840, the decompiled lines 153 to 171): `true`
    /// for a DISTANCE (type 0) `d` if a bond of the first end of `d` (the list +168, its count at +16) has a d node of
    /// the type 46 whose other bond (+64) is on the second end of `d`. O(b) in the bonds of the first end.
    #[must_use]
    pub fn distance_has_type_46_partner(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.kind.0 != 0 {
            return false;
        }
        let first = self.bonds[node.bonds[0]].g_node;
        let second = self.bonds[node.bonds[1]].g_node;
        let mut next = self.bond_lists[self.g_nodes[first].bonds].head();
        for _ in 0..self.g_nodes[first].bond_counts.0[0].max(0) {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            if self.d_nodes[self.bonds[h].d_node].kind.0 == TYPE_46 && self.bond_partner_g(h) == second {
                return true;
            }
        }
        false
    }

    /// Write an s index into a node, as `DCM2_g_node::set_s_index(case)` does. O(1).
    fn write_s_index(&mut self, v: Id<GNode>, s: SIndex) {
        let node = &mut self.g_nodes[v];
        (node.s_index, node.s_index_case) = (s.value, s.case);
        node.flags |= super::resolve::S_INDEX_SET;
    }

    /// `DCM2_variable_g_node::calculate_s_index()` (slot 182, 0xb7e3f0). O(t).
    ///
    /// With one active cf node that is an e node, the derivative d of the term ([`Self::cf_derivative_value`]) gives the
    /// result: for a linear equation it is the coefficient, for a non-linear equation the answer of
    /// `equation_derivative_value`. If the derivative does not fail and the angular resolution (manager globals +96,
    /// or 1e-8 with `solving_for_foa`) is not more than |d|, the case is 4. Else the s index is `define_from_single_double(0.0)`. Each other case gives
    /// the case 4.
    ///
    /// # Panics
    ///
    /// As [`Self::cf_derivative_value`].
    #[must_use]
    pub fn public_variable_s_index(&mut self, v: Id<GNode>) -> SIndex {
        let cfs = self.active_cfs(v);
        let [Cf::Equation(e)] = cfs[..] else {
            return SIndex::new(SIndexCase(4));
        };
        // An inequality variable (0xb7e380) gives the case 4 before the derivative.
        if self.inequality_variable(v) {
            return SIndex::new(SIndexCase(4));
        }
        // `solving_for_foa` (the g2 globals byte +104) gives the tolerance 1e-8.
        let resolution = if self.solving_for_foa(self.partition_of(v)) {
            1.0e-8
        } else {
            self.globals.resolutions.angular
        };
        if self
            .cf_derivative_value(e, v)
            .is_some_and(|d| crate::branch::jbe(resolution, d.abs()))
        {
            return SIndex::new(SIndexCase(4));
        }
        let mut s = SIndex::new(SIndexCase(4));
        s.define_from_single_double(0.0);
        s
    }

    /// `DCM2_variable_g_node::resolve(R, U, D)` (slot 174, 0xb7cbf0). The result is `true`. O(t²) in the terms.
    ///
    /// 1. `resolve_common` (0x902ef0): the head of R, the next sequence number, and the status 11.
    /// 2. For each active cf node, from the head (the count is read again after each node):
    ///    - a d node: slot 56 (`make_readout`) and slot 85 (`move_supports`) of the d node
    ///      ([`Self::public_variable_resolve_dimension`]).
    ///    - an e node: an equation that is not linear (slot 154) calls `set_undo_for_dynamic(0, 0, 1)` (0xb7be10), which
    ///      clears the byte +128 of the scalar freedom. Then for each term of the e node, the newest first: the term of
    ///      the variable gives the e node the status 11 (slot 29). Each other term becomes passive
    ///      (`DCM2_ap_node::passify`), and its g node gets `move_now_resolvable_to_unknown_list` (slot 177). Then the d
    ///      node of a dimension variable that is not resolved (the status of the state is not 6 thru 15) and not
    ///      dormant gets slot 85 (`move_supports`) on U.
    /// 3. Slot 176 (`DCM2_g_node::move_supports`): slot 6 of the node data on U.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::public_variable_resolve_dimension`].
    pub fn public_variable_resolve(&mut self, p: Id<Partition>, v: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        self.chain_resolve_common(p, v);
        let mut i = 0;
        while let Some(&cf) = self.active_cfs(v).get(i) {
            let e = match cf {
                Cf::Equation(e) => e,
                Cf::Dimension(d) => {
                    self.public_variable_resolve_dimension(p, v, d, unknown);
                    i += 1;
                    continue;
                }
                Cf::Radius(r) => {
                    self.public_variable_resolve_radius(p, v, r, unknown);
                    i += 1;
                    continue;
                }
            };
            if !matches!(self.e_nodes[e].equation.kind, EType::LINEAR | EType::RIGID_LINEAR) {
                // Slot 75 (`set_undo_for_dynamic(0, 0, 1)`, 0xb7be10): the byte +128 of the scalar freedom.
                self.public_variable_mut(v).undo_for_dynamic = false;
            }
            for index in 0..self.e_nodes[e].terms.len() {
                let other = self.e_nodes[e].terms[index].variable;
                if other == v {
                    self.set_e_status(e, RESOLVED);
                    continue;
                }
                self.set_term_cf_passive(e, index, true);
                self.move_now_resolvable_to_unknown_list(p, other, unknown);
                if !self.is_public_variable(other) {
                    continue;
                }
                // `DCM2_s_node::resolved` (0x9d6ff0), then slot 135 (`DCM2_d_node::dormant`, 0x3fe510, and
                // `DCM2_r_node::dormant`, 0x93f340), which is false because the port has no dormant lists.
                match self.public_variable(other).dimension {
                    Some(VNode::D(d)) if !self.d_resolved(d) => self.d_move_supports(p, d, unknown),
                    Some(VNode::R(r)) if !self.r_resolved(r) => self.r_move_supports(p, r, unknown),
                    _ => {}
                }
            }
            // A passive term of this e node is not in the list now: the next active cf node has the index i + 1.
            i += 1;
        }
        self.move_supports(p, v, unknown);
        true
    }

    /// `DCM2_s_node::set_status(status, 0)` (slot 29) of an e node: the internal status in the slot of the present
    /// state. O(1).
    pub fn set_e_status(&mut self, e: Id<ENode>, status: i32) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.e_nodes[e].s_status[k] = status;
    }

    /// `DCM2_e_node::required_value(cf, &value)` (slot 94, 0x45b8f0): the value of the variable `v` that gives the
    /// residual 0. The result is `None` for a failure. O(t) for a linear equation, O(k) in the iterations of the solve
    /// for a non-linear equation.
    ///
    /// An equation that is not a linear expression (slot 155) gives [`Self::nl_required_value`]. For a linear equation,
    /// with c the coefficient of `v`: the result is `None` if c is 0.0. Else r = −(k + offset), then r = r − x_j·c_j for
    /// each other term, the newest first, then the value r / c. The constant (`DCM2_linear_equation::value`, 0x45c860)
    /// is +40 plus +24, because the manager globals byte +146 is 0. Each coefficient is the cached value (+16,
    /// 0x45d460).
    pub fn required_value(&mut self, e: Id<ENode>, v: Id<GNode>) -> Option<f64> {
        if self.e_nodes[e].equation.kind == EType::NON_LINEAR {
            return self.nl_required_value(e, v);
        }
        self.linear_required_value(e, v)
    }

    /// The linear part of [`Self::required_value`]: the value of the variable `v` that gives the residual 0 of the
    /// linear equation `e`, or `None` if the coefficient of `v` is 0.0. O(t).
    ///
    /// # Panics
    ///
    /// If `v` is not a term of `e`.
    #[must_use]
    pub fn linear_required_value(&self, e: Id<ENode>, v: Id<GNode>) -> Option<f64> {
        let node = &self.e_nodes[e];
        let c = self.term_of(e, v).value;
        if c == 0.0 {
            return None;
        }
        let mut r = -(node.equation.constant + node.equation.offset);
        let state = self.globals.apply_state;
        for term in node.terms.iter().filter(|term| term.variable != v) {
            let x = self.public_variable(term.variable).value_in(state);
            r -= x * term.value;
        }
        Some(r / c)
    }

    /// `DCM2_variable_g_node::compute(args)` (slot 185, 0xb7ea90) with `compute_without_inequalities` (0xb7d2a0) and
    /// `compute_value_without_inequalities` (0xb7d190). The result is `true` if the variable is solved. O(t).
    ///
    /// 1. A variable that is not `RESOLVED`, or with the root −1, gives `true`.
    /// 2. More than one active cf node: the t status 0 and `false`.
    /// 3. The head of the active cf list gives the value through slot 94: `required_value` of an e node, or of a d
    ///    node ([`Self::public_variable_dimension_value`]). A failure with an active cf node gives the t status 0 and
    ///    `false`. An angle variable wraps the value of a d node owner, and not the value of an e node. A free variable
    ///    with no active cf node keeps the value of the present state. A dimension variable with no active cf node
    ///    gets the value of its d node through the passive cf node +128, and keeps its value after a failure.
    /// 4. An incremental compute marks the node if |new − old| is more than the angular resolution (byte +552 is 0).
    ///    Else, if the cf node is a term of an e node (slot 4 of its owner, `an_e_node`) whose equation is not linear
    ///    (slot 154 of slot 69, `actual_e_node()->linear_equation()`), `invalidate_incremental` (0x659c40) writes 4 into
    ///    the incremental status of the partition (+2816). Measured with `gdb` in the first drag of the generated wide
    ///    model of the seed 10045: the arc length equation gives the status 4, thus `drag` (0x438850) marks the
    ///    resolved list incremental after the full compute.
    /// 5. `set_value` ([`Self::public_variable_set_value`]), then `restore_graph`: `activate_transient_bonds` (0xb7d5d0,
    ///    [`Self::public_variable_activate_transient_bonds`]) makes the bonds of a d node active if its cf node is the
    ///    only active cf node. Then the status 11 becomes 13.
    ///
    /// The cf node of an r node (`DCM_add_vr`) gives the value of slot 94 of the r node ([`Self::r_required_value`]),
    /// also as the passive cf node +528 with no active cf node.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::public_variable_dimension_value`].
    pub fn public_variable_compute(&mut self, v: Id<GNode>, args: &ComputeArgs) -> bool {
        if self.s_status(v) != RESOLVED || self.g_nodes[v].root_number == -1 {
            return true;
        }
        let cfs = self.active_cfs(v);
        if self.inequality_variable(v) {
            // Slot 155 (`linear_expression`) of slot 69 of the owner of the head of the cf list. The slot 69 of a d
            // node or an r node is `actual_d_node`, whose slot 155 is not `linear_expression`.
            let Some(&Cf::Equation(e)) = cfs.first() else {
                panic!(
                    "DCM2_variable_g_node::compute (0xb7ea90) of an inequality variable with a d node or an r node at \
                     the head of its cf list reads slot 155 of the d node (effective_type): not in the slice"
                );
            };
            if self.e_linear_expression(e) {
                return self.compute_with_inequalities(v, args);
            }
            assert!(
                !cfs.iter()
                    .any(|cf| matches!(cf, Cf::Equation(e) if self.e_nodes[*e].class.inequality())),
                "DCM2_variable_g_node::compute_without_inequalities (0xb7d2a0) with the cf node of an inequality and \
                 an e node that is not a linear expression at the head is not in the slice"
            );
        }
        let k = self.globals.apply_state.slot();
        if cfs.len() > 1 {
            self.g_nodes[v].t_status[k] = TStatus::Failed;
            return false;
        }
        let old = self.public_variable(v).value_in(self.globals.apply_state);
        let value = match (cfs.first(), self.public_variable(v).dimension) {
            // The angle wrap of `compute_value_without_inequalities` (0xb7d190) needs slot 3 (`a_d_node`) of the owner
            // of the cf node: an e node gives no wrap, also for an angle variable.
            (Some(&Cf::Equation(e)), _) => {
                let Some(value) = self.required_value(e, v) else {
                    self.g_nodes[v].t_status[k] = TStatus::Failed;
                    return false;
                };
                value
            }
            // The cf node of the d node at the head: slot 94 of the d node (task X.7).
            (Some(&Cf::Dimension(d)), _) => {
                let Some(value) = self.public_variable_dimension_value(v, d) else {
                    self.g_nodes[v].t_status[k] = TStatus::Failed;
                    return false;
                };
                value
            }
            // The cf node of an r node: slot 94 of the r node. `add_radius_variable` makes no angle variable, thus no
            // wrap occurs.
            (Some(&Cf::Radius(r)), _) => {
                let Some(value) = self.r_required_value(r) else {
                    self.g_nodes[v].t_status[k] = TStatus::Failed;
                    return false;
                };
                value
            }
            // No active cf node and no d node: the cf node v4 is null, thus the value stays (v11 = v6, reading only).
            (None, None) => old,
            // No active cf node: v4 is the passive cf node of the d node (+128, the decompiled lines 31 to 36), and
            // slot 94 of the d node gives the value. A failure with no active cf node keeps the value v20 of the
            // present state (slot 92 fails before slot 94 writes the value) and gives no t status.
            (None, Some(VNode::D(d))) => self.public_variable_dimension_value(v, d).unwrap_or(old),
            (None, Some(VNode::R(r))) => self.r_required_value(r).unwrap_or(old),
        };
        if args.incremental {
            if !crate::branch::jbe((value - old).abs(), self.globals.resolutions.angular) {
                self.mark_incremental(v);
            } else if let Some(&Cf::Equation(e)) = cfs.first()
                && self.e_nodes[e].equation.kind == EType::NON_LINEAR
            {
                // `invalidate_incremental` (0x659c40) writes 4 into the incremental status (+2816).
                let p = self.partition_of(v);
                self.partitions[p].incremental_status = 4;
            }
        }
        self.public_variable_set_value(v, value);
        // `restore_graph` (slot 186, 0xb7bd80): slot 214, then the status 11 becomes 13.
        self.public_variable_activate_transient_bonds(v);
        if self.s_status(v) == RESOLVED {
            self.set_node_status(v, UNDER_DEF);
        }
        true
    }

    /// `DCM2_variable_g_node::set_value(value, a2, a3)` (slot 369, 0xb7d820). O(1).
    ///
    /// The scalar freedom gets the value in the present state
    /// ([`super::variables::PublicVariable::set_value_in`]). A dimension variable then writes the value, or its
    /// negative for a distance with the start sign 1, two times into the dimension data of its d node (slot 117 of
    /// `variable_v` and of the d node of the cf node). The variable of an r node is not a distance variable: it writes
    /// the value two times into the dimension data of its r node (slot 117, `DCM2_v_node::set_dimension_value`,
    /// 0xb85b00).
    ///
    /// # Panics
    ///
    /// For the variable of the terms of a p node: refer to [`Self::public_variable_set_value_with`].
    pub fn public_variable_set_value(&mut self, v: Id<GNode>, value: f64) {
        self.public_variable_set_value_with(v, value, false);
    }

    /// [`Self::public_variable_set_value`] with the argument a3 of `set_value(value, a2, a3)`, which the variable
    /// gives to `DCM2_d_node::set_dimension_value(value, a3)` (slot 117, 0x404660). O(1).
    ///
    /// The d node of the variable of the terms of a p node is a PARAMETER_VALUE (46): its slot 117 does not write the
    /// dimension data. With a3 `true` it does nothing. With a3 `false` and a free p node, it writes the value into
    /// the help parameter of the end of the bond of the p node (`DCM2_dim_end::set_locked_help_parameter`, 0x389970).
    /// `reset_geometry_for_compute` (0xb7e280), `initialise_for_resolve` (0xb7e220), and `jiggle` (0xb7eb30) give a3
    /// `true`. As for the
    /// other d nodes, the write occurs two times ([`Self::var_para_set_dimension_value`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::var_para_set_dimension_value`].
    pub fn public_variable_set_value_with(&mut self, v: Id<GNode>, value: f64, a3: bool) {
        if self.is_var_para_variable(v) {
            let state = self.globals.apply_state;
            self.public_variable_mut(v).set_value_in(state, value);
            if !a3 {
                let Some(VNode::D(d)) = self.public_variable(v).dimension else {
                    unreachable!("the variable of a p node has its d node");
                };
                self.var_para_set_dimension_value(d, value);
                self.var_para_set_dimension_value(d, value);
            }
            return;
        }
        let state = self.globals.apply_state;
        let data = self.public_variable_mut(v);
        data.set_value_in(state, value);
        match data.dimension {
            Some(VNode::D(d)) => {
                let negative = data.start_sign == 1 && self.d_nodes[d].kind.0 == 0;
                let signed = if negative { -value } else { value };
                self.d_nodes[d].data.set_value(signed);
                self.d_nodes[d].data.set_value(signed);
            }
            Some(VNode::R(r)) => {
                self.r_nodes[r].data.set_value(value);
                self.r_nodes[r].data.set_value(value);
            }
            None => {}
        }
    }

    /// `DCM2_variable_g_node::set_value(value, a2, a3)` (slot 369, 0xb7d820) of a public variable
    /// ([`Self::public_variable_set_value`]) or of the variable of a chain ([`Self::variable_set_value`]). O(1).
    ///
    /// # Panics
    ///
    /// If `v` is not a variable g node, and for the panics of [`Self::public_variable_set_value_with`].
    pub fn variable_g_set_value(&mut self, v: Id<GNode>, value: f64) {
        self.variable_g_set_value_with(v, value, false);
    }

    /// [`Self::variable_g_set_value`] with the argument a3 of `set_value(value, a2, a3)`: refer to
    /// [`Self::public_variable_set_value_with`]. O(1).
    pub(crate) fn variable_g_set_value_with(&mut self, v: Id<GNode>, value: f64, a3: bool) {
        if self.g_nodes[v].rho_variable.is_some() {
            self.rho_variable_set_value(v, value);
        } else if self.is_public_variable(v) {
            self.public_variable_set_value_with(v, value, a3);
        } else {
            self.variable_set_value(v, value);
        }
    }

    /// `DCM2_variable_g_node::reset_geometry_for_compute()` (slot 243, 0xb7e280) of a public variable or of the
    /// variable of a chain: slot 29 of the scalar freedom (`reset_for_compute`, 0x599f50, with the g2 globals byte
    /// +136), then `set_value(0, 1, value(1))` with the value of the present state, then the t status 2. O(1).
    ///
    /// Measured with `gdb` in `k6_chain_four` for the variable of the chain: in the state 5, the transform of slot 1
    /// becomes −0.0 (0x8000000000000000), and the value stays the start value.
    pub(crate) fn variable_g_reset_for_compute(&mut self, v: Id<GNode>) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let (transforms, undo_for_dynamic) = self.variable_g_transforms_mut(v);
        crate::model::scalar_freedom::reset_for_compute(transforms, state, undo_for_dynamic, undone);
        let value = self.variable_g_value_in(v, state);
        self.variable_g_set_value_with(v, value, true);
        self.g_nodes[v].t_status[state.slot()] = TStatus::Exact;
    }

    /// `DCM2_variable_g_node::initialise_for_resolve(a1)` (slot 239, 0xb7e220) of a public variable or of the
    /// variable of a chain: slot 24 of the scalar freedom (`initialise_for_resolve`, 0x599450: the transforms become
    /// 0), then `set_value(0, 1, value(1))` with the value of the present state. O(1).
    ///
    /// Measured with `gdb` in `k6_chain_four`: `re_evaluate_compute` calls it on the variable of the chain through
    /// `DCM2_g_node_list::initialise_for_resolve` (0x727f20) in the state 1, after the resolve.
    pub(crate) fn variable_g_initialise_for_resolve(&mut self, v: Id<GNode>) {
        let state = self.globals.apply_state;
        crate::model::scalar_freedom::initialise_for_resolve(self.variable_g_transforms_mut(v).0);
        let value = self.variable_g_value_in(v, state);
        self.variable_g_set_value_with(v, value, true);
    }

    /// `DCM2_variable_g_node::set_solved_status(f, at)` (slot 102, 0xb4bb30) of a public variable or of the variable
    /// of a chain: the internal status 12 if the value of the present state and the value of the state `at` agree to
    /// the tolerance, else 13. O(1).
    ///
    /// The angular tolerance is a = `minsd(A, 1000·R)` (A and R are the manager globals +96 and +104), and the linear
    /// tolerance is l = `maxsd(a, 10·Lg)` (Lg is the linear accuracy of the g2 globals +88). With `f`, or if the worse
    /// of the t status +216 and the t status of `at` (2 for `at` = 0) is 1, a becomes `maxsd(A, a)` and l becomes
    /// `maxsd(L, l)` (L is the manager globals +88). The byte +552 ([`Self::variable_resolution_byte`]) selects l,
    /// else a. The compare is `comisd` with `jbe`.
    ///
    /// Measured in `k6_chain_four` with `at` = 5: the value 0x4012f9422c23c47e of the state 4 and the value
    /// 0x4012fa6e9a2fda2c of the state 5 give 13 (the byte +552 is 0). The function does not write +508.
    pub(crate) fn variable_g_set_solved_status(&mut self, v: Id<GNode>, f: bool, at: crate::model::view::ApplyState) {
        let (now, then) = (
            self.variable_g_value_in(v, self.globals.apply_state),
            self.variable_g_value_in(v, at),
        );
        let linear_byte = self.variable_resolution_byte(v);
        let node = &self.g_nodes[v];
        let t_at = if at.0 == 0 {
            TStatus::Exact
        } else {
            node.t_status[at.slot()]
        };
        let wide = f || node.t_status[0].worse(t_at) == TStatus::Resolution;
        let r = &self.globals.resolutions;
        let relative = 1000.0 * r.relative;
        let base = if r.angular < relative { r.angular } else { relative };
        let ten_lg = 10.0 * self.globals.linear_accuracy;
        let linear = if base > ten_lg { base } else { ten_lg };
        let tolerance = match (linear_byte, wide) {
            (true, true) if r.linear > linear => r.linear,
            (true, _) => linear,
            (false, true) if r.angular > base => r.angular,
            (false, _) => base,
        };
        let status = if crate::branch::jbe((now - then).abs(), tolerance) {
            12
        } else {
            13
        };
        self.set_g_status(v, status);
    }

    /// `DCM2_variable_g_node::jiggle(jiggler, size, rotate)` (slot 244, 0xb7eb30) of a public variable: refer to
    /// [`Self::variable_g_jiggle`]. O(1).
    pub fn public_variable_jiggle(&mut self, v: Id<GNode>, jiggler: &mut Jiggler, size: f64, rotate: bool) -> bool {
        self.variable_g_jiggle(v, jiggler, size, rotate)
    }

    /// `DCM2_variable_g_node::jiggle(jiggler, size, rotate)` (slot 244, 0xb7eb30) of a public variable or of the
    /// variable of a chain. The result is `true` if the value moved. O(1).
    ///
    /// A fixed variable (+140 = 0) does not move. Else the generator makes `make_transform1((0, 0), factor)`, the
    /// jiggler counts one more, and the variable gets its value plus the x of the translation with slot 369
    /// `set_value(value, false, true)`: with a3 `true`, the variable of the terms of a p node does not lock the help
    /// parameter of its end.
    ///
    /// Then an inequality variable ([`Self::inequality_variable`]) that is not a rho variable (slot 312) gets its
    /// bounds ([`Self::variable_bounds`]). If the new value is at or outside a bound (`min >= x` or `x >= max`, false
    /// for a NaN), the value becomes `x − (tx + tx)` with `set_value(value, false, false)`: the jiggle goes to the
    /// other side. Measured with `gdb` in the ineq session 2236: the variable 6 at its maximum −2.75 gets the jiggled
    /// value −2.7500930…, thus the jiggled compute keeps the value, and the status is 13 (under defined).
    ///
    /// Measured with `gdb` in the `api` session of the seed 3412: the jiggle of the resolved list in the
    /// `autodim_evaluate` of `DCM_autodimension` does not write +32 of the help parameter of the COINCIDENT on the
    /// ellipse, thus `jiggle_help_points` moves that help parameter and the jiggler counts one more. The jiggle of the
    /// unresolved list then gives the scalable set the transform of the point 37, and the candidate (37, 101) is not
    /// possible.
    ///
    /// Measured with `gdb` in `k6_chain_four`: the variable of the chain (+140 = 2) gets the numerator 2 of the
    /// jiggler, and the two points after it in the resolved list get 3 and 4. The jiggled value is
    /// 0x4012f9fa63711b94.
    pub fn variable_g_jiggle(&mut self, v: Id<GNode>, jiggler: &mut Jiggler, size: f64, rotate: bool) -> bool {
        if self.g_nodes[v].fixed == FixedState::FIXED {
            return false;
        }
        let generator = PerturbationGenerator::new(&self.globals, size, rotate);
        let factor = jiggler.factor();
        let t = generator.make_transform1(d3u::geom::Vec2::new(0.0, 0.0), factor);
        jiggler.inc_jiggle_factor();
        let state = self.globals.apply_state;
        let value = self.variable_g_value_in(v, state);
        self.variable_g_set_value_with(v, value + t.tx, true);
        if self.inequality_variable(v) && self.g_nodes[v].rho_variable.is_none() {
            let (minimum, maximum) = self.variable_bounds(v);
            let x = self.variable_g_value_in(v, state);
            if minimum.is_some_and(|m| m >= x) || maximum.is_some_and(|m| x >= m) {
                self.variable_g_set_value_with(v, x - (t.tx + t.tx), false);
            }
        }
        true
    }

    /// `DCM2_variable_g_node::bounds()` (0xb7e4e0) of a public variable: the minimum and the maximum of the active
    /// inequality e nodes of its cf list (+344, from the head to the first passive cf node). O(t).
    ///
    /// The bytes +0 and +1 of the result object: refer to [`Self::variable_bounds_data`]. The tolerance (+24) and the
    /// valid flag (+32) are read only by `compute_value_from_inequalities` (0xb7e7c0). A walk that a small coefficient
    /// stops keeps the bounds that it found before.
    #[must_use]
    pub fn variable_bounds(&self, v: Id<GNode>) -> (Option<f64>, Option<f64>) {
        let bounds = self.variable_bounds_data(v);
        (bounds.minimum, bounds.maximum)
    }

    /// The equation part of `initialise_nodes` (0x640540): `DCM2_e_node_list::initialise` (+184). O(e + t). The cf
    /// node of each dimension variable becomes active before, in `DCM2_d_node::activate` (0x414b30) of the d node
    /// list.
    ///
    /// `DCM2_e_node::initialise` (0x45bcf0): the dword +272 becomes 0, `DCM2_v_node::activate(1)`, each term becomes
    /// active, then `DCM2_v_node::initialise` (0xb85c00): the two stored statuses get the status of the present
    /// state, slot 29 (`DCM2_s_node::set_status(1, 0)`, 0x9d6660) writes the status 1 (`UNRESOLVED`) into the slot of
    /// the state, and slot 33 (`copy_status_to_computing_slots`, 0x9d6590) copies it into the three slots. In the
    /// first solve iteration the previous public statuses get the status. `set_rigid_flag(i_am_rigid())` is false for
    /// a linear equation.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 544 (step 40): the two calls write the status 1 into the
    /// equation 9 and the DISTANCE 7, and no resolve writes 11 after them. Thus the public status of the two is 3
    /// (`D_OVER_DEFINED`).
    pub fn initialise_equations(&mut self, p: Id<Partition>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        if let Some(list) = self.partitions[p].equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                for index in 0..self.e_nodes[e].terms.len() {
                    self.set_term_cf_passive(e, index, false);
                }
                let node = &mut self.e_nodes[e];
                node.stored_status = [node.s_status[k]; 2];
                node.s_status = [UNRESOLVED; 3];
                if iteration == 1 {
                    node.previous_status = [node.status; 2];
                }
                // `DCM2_v_node::initialise` (0xb85c00) clears the bits 0, 1, and 4 of +228.
                node.depends_on_inequality = false;
                node.fully_incremental = false;
                // `DCM2_linear_inequality_e_node::initialise` (0x65bd70) adds 1 to the dword +208 of the global data.
                if node.class == super::e_node::EClass::LinearInequality {
                    let data = &mut self.partitions[p].global_data;
                    data.linear_inequalities = data.linear_inequalities.wrapping_add(1);
                }
            }
        }
    }

    /// `DCM2_variable_g_node::initialise` (slot 194, 0xb7f7f0) after the base of the g node: `initialise_value`
    /// (0xb7d8d0). A free variable reads `variable_start_value`, and a dimension variable measures its d node or its r
    /// node. O(1).
    pub(crate) fn initialise_public_variable(&mut self, v: Id<GNode>) {
        match self.public_variable(v).dimension {
            None => {
                let start = self.app.variable_start_value(self.geometry(v).app);
                self.set_start_value(v, start);
            }
            Some(VNode::D(d)) => self.public_variable_initialise_value(v, d),
            Some(VNode::R(r)) => self.radius_variable_initialise_value(v, r),
        }
    }
    /// `DCM2_variable_g_node::fixed_freedoms(&f, a2)` (slot 88, 0xb7e370): the freedoms (+136) and the rigid freedoms
    /// 0, also for a fixed variable. O(1).
    #[must_use]
    pub fn public_variable_fixed_freedoms(&self, v: Id<GNode>) -> (i32, i32) {
        (i32::try_from(self.g_nodes[v].freedoms).unwrap_or(i32::MAX), 0)
    }

    /// `DCM2_variable_g_node::rigid_equation_variable()` (0xb7ef60): `true` if one of the active cf nodes (the first
    /// +16 of the list +344) is an e node (slot 4) with the rigid flag (+232 bit 0). O(t).
    ///
    /// `DCM2_e_node::initialise` writes the flag with `set_rigid_flag(i_am_rigid())` ([`Self::e_i_am_rigid`]). The
    /// variable of a chain has no term of an e node.
    #[must_use]
    pub fn rigid_equation_variable(&self, v: Id<GNode>) -> bool {
        self.is_public_variable(v)
            && self
                .active_cfs(v)
                .iter()
                .any(|cf| matches!(cf, Cf::Equation(e) if self.e_i_am_rigid(*e)))
    }

    /// `DCM2_e_node::active()` (0x45a690): `true` if the e node has no term, or if the passive dword (+52) of the cf
    /// node of its newest term is 0. O(1).
    #[must_use]
    pub fn e_node_active(&self, e: Id<ENode>) -> bool {
        self.e_nodes[e].terms.first().is_none_or(|term| !term.passive)
    }

    /// The e node loop of `count_constraints` (0x64ce10, the decompiled lines 264 thru 278): the count of the e
    /// nodes of the e node list (+184) that are not an inequality (slot 1280) and are active. O(e).
    #[must_use]
    pub fn active_equation_count(&self, p: Id<Partition>) -> i32 {
        let Some(list) = self.partitions[p].equations else {
            return 0;
        };
        let count = nodes_of(&self.e_nodes, &self.e_lists, list)
            .into_iter()
            .filter(|&e| {
                let kind = self.e_nodes[e].equation.kind;
                !matches!(kind, EType::INEQUALITY | EType::RIGID_LINEAR_INEQUALITY) && self.e_node_active(e)
            })
            .count();
        i32::try_from(count).expect("the e node count fits in an int")
    }
}

/// Return `true` if `DCM2_d_node::dependee` (0x7952b0) gives the second end for the constraint type `kind`: the type
/// 15, and the types 24 thru 66 with a bit of 0x40080000001 at `kind − 24` (an unsigned compare with 0x2A). O(1).
const fn has_dependee(kind: i32) -> bool {
    let bit = kind.wrapping_sub(24) as u32;
    kind == 15 || (bit <= 0x2A && (DEPENDEE_TYPES >> bit) & 1 != 0)
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, SolvingMode};

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn the_dependee_types_are_15_24_55_and_66() {
        let types: Vec<i32> = (-2..80).filter(|&t| has_dependee(t)).collect();
        assert_eq!(types, vec![15, 24, 55, 66]);
    }

    #[test]
    fn a_distance_between_two_points_has_no_dependee_and_no_type_46_partner() {
        let (s, _, _) = linear_two_variables();
        let d = s.d_nodes.iter().map(|(d, _)| d).next().expect("the distance");
        assert_eq!(s.d_dependee(d), None);
        assert!(!s.distance_has_type_46_partner(d));
    }

    /// The e records of a subdiagram add the required values of the terms of their linear equations to the largest
    /// dimension value (+256 of `process_for_compute`, the loop at 0xac98fe): v2 = 2·v3 = 10 for the equation 4,
    /// v3 = v2/2 = 0.5, and v3 = 3 for the equation 7.
    #[test]
    fn the_largest_dimension_value_counts_the_required_values_of_the_equations() {
        let (s, [v2, _], [e4, e7]) = linear_two_variables();
        let mut sub = crate::numeric::subdiagram::Subdiagram::new(v2, false);
        sub.equations = vec![e7];
        assert_eq!(s.largest_dimension_value(&sub), 3.0);
        sub.equations = vec![e4, e7];
        assert_eq!(s.largest_dimension_value(&sub), 10.0);
    }

    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 1.0), (3, 5.0)]);
        app.equations.insert(4, (0, 0.0));
        app.equations.insert(7, (0, -3.0));
        app.coefficients.extend([(5, 1.0), (6, -2.0), (8, 1.0)]);
        System::new(app, 1.0e-8, 1000.0)
    }

    /// The model of `e2_linear_two_variables` with the ids of the TestApp: the fixed point 1, the point 9, the distance
    /// 20 with the variable 3, the free variable 2, and the equations 4 (v2 − 2·v3 = 0) and 7 (v3 − 3 = 0).
    fn linear_two_variables() -> (System<TestApp>, [Id<GNode>; 2], [Id<ENode>; 2]) {
        let mut s = system();
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(9, Shape::Point([3.0, 4.0]));
        s.app.dimensions.insert(20, (DType::Distance, 5.0));
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let g9 = s.add_g(AppPtr::from_addr(9)).expect("point 9");
        let d = s.add_d(AppPtr::from_addr(20), g1, g9).expect("the distance");
        s.fix(g1);
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let v3 = s.add_dimension_variable(AppPtr::from_addr(3), d);
        let e4 = s.add_equation(AppPtr::from_addr(4)).expect("equation 4");
        s.add_term(AppPtr::from_addr(5), e4, v2);
        s.add_term(AppPtr::from_addr(6), e4, v3);
        let e7 = s.add_equation(AppPtr::from_addr(7)).expect("equation 7");
        s.add_term(AppPtr::from_addr(8), e7, v3);
        let _ = s.app.take_log();
        (s, [v2, v3], [e4, e7])
    }

    #[test]
    fn the_constructive_solve_gives_the_values_the_statuses_and_the_balance_of_the_record() {
        let (mut s, [v2, v3], [e4, e7]) = linear_two_variables();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let log = s.app.take_log();
        let outputs: Vec<&String> = log
            .iter()
            .filter(|l| l.starts_with("variable_") || l.contains("_status("))
            .collect();
        assert_eq!(
            outputs,
            [
                "variable_start_value(2) = 1",
                "variable_new_value(3, 3)",
                "variable_new_value(6, 2)",
                "v_status(0, 10, 3)",
                "v_status(0, 10, 2)",
                "g_status(0, 11, 9)",
                "new_underdefined_status(0, 16, 9)",
                "d_status(0, 11, 20)",
                "e_status(0, 11, 4)",
                "e_status(0, 11, 7)",
            ]
        );
        assert_eq!((s.variable_value(v2), s.variable_value(v3)), (6.0, 3.0));
        assert_eq!((s.status_v(v2), s.status_e(e4), s.status_e(e7)), (10, 11, 11));
        assert_eq!(s.constraint_balance().1, [4, 3, 1]);
        // The resolve of v2 made the term of v3 in e4 passive, and the resolve of point 9 the cf node of d 20.
        assert!(s.e_nodes[e4].terms[0].passive && s.public_variable(v3).dimension_passive);
        assert_eq!(s.active_cfs(v3), vec![Cf::Equation(e7)]);
        let app = s.delete();
        let erased: Vec<String> = app.take_log().into_iter().filter(|l| l.starts_with("erased")).collect();
        assert_eq!(
            erased,
            [
                "erased_node(4, 3)",
                "erased_node(1, 20)",
                "erased_node(3, 4)",
                "erased_node(3, 7)",
                "erased_node(0, 9)",
                "erased_node(0, 1)",
                "erased_node(4, 2)",
            ]
        );
    }

    /// `DCM_evaluate` runs the same constructive solve as `DCM_re_evaluate`: the partition `evaluate` (0x64f570) has
    /// no step of its own for the equations.
    #[test]
    fn evaluate_gives_the_values_of_the_constructive_solve() {
        let (mut s, [v2, v3], [e4, e7]) = linear_two_variables();
        s.evaluate(SolvingMode::StandardSolve);
        assert_eq!((s.variable_value(v2), s.variable_value(v3)), (6.0, 3.0));
        assert_eq!((s.status_v(v2), s.status_e(e4), s.status_e(e7)), (10, 11, 11));
    }

    #[test]
    fn the_resolve_stage_counts_the_active_cf_nodes() {
        let (mut s, [v2, v3], [e4, _]) = linear_two_variables();
        // v3 has the terms of e7 and e4 and the cf node of its d node, v2 has the term of e4 only.
        assert_eq!(s.active_cfs(v3).len(), 3);
        assert_eq!(s.public_variable_resolvable(v3), 0);
        assert_eq!(s.public_variable_resolvable(v2), 4);
        // A linear equation gives the level 3 and the case 4 of the s index (|c| = 1 is more than the resolution).
        assert_eq!(s.public_variable_mark_resolved(v2), 3);
        assert_eq!(s.g_nodes[v2].resolvable_type, 4);
        assert_eq!(s.public_variable_s_index(v2).case, SIndexCase(4));
        // The required value of v2 from e4 with v3 = 3 in the state 4 (a write in the state 0 changes nothing).
        s.globals.apply_state = crate::model::view::ApplyState(4);
        s.public_variable_set_value(v3, 3.0);
        assert_eq!(s.required_value(e4, v2), Some(6.0));
        s.e_nodes[e4].terms[1].value = 0.0;
        assert_eq!(s.required_value(e4, v2), None);
    }

    #[test]
    fn set_value_writes_the_slot_of_the_state_and_the_dimension_data() {
        let (mut s, [v2, v3], _) = linear_two_variables();
        s.globals.apply_state = crate::model::view::ApplyState(5);
        s.public_variable_set_value(v3, 3.5);
        let d = s.public_variable(v3).dimension;
        let Some(VNode::D(d)) = d else {
            panic!("a dimension variable")
        };
        assert_eq!(s.d_nodes[d].data.value(), 3.5);
        let data = s.public_variable(v3);
        // The state 5 composes slot 2 with slot 1: the transform of slot 2 is (3.5 − 5) − 0.
        assert_eq!(data.value_in(crate::model::view::ApplyState(5)), 3.5);
        assert_eq!(
            (data.transforms[2], data.transform_in(crate::model::view::ApplyState(5))),
            (-1.5, -1.5)
        );
        assert_eq!(data.value_in(crate::model::view::ApplyState(0)), 5.0);
        // The status test compares the value of the present state with the value of the state `at`.
        s.globals.apply_state = crate::model::view::ApplyState(0);
        s.variable_g_set_solved_status(v3, false, crate::model::view::ApplyState(5));
        let k = super::super::edit::status_slot(0);
        assert_eq!(s.g_nodes[v3].s_status[k], 13);
        s.variable_g_set_solved_status(v2, false, crate::model::view::ApplyState(5));
        assert_eq!(s.g_nodes[v2].s_status[k], 12);
    }

    /// The dimension variable v3 of a DISTANCE has the byte +552, thus the equation e4 of v2 and v3 uses the first
    /// tolerance (`solve_to_machine`, 0x45a370, gives `false`). The free variable v2 has the byte 0.
    #[test]
    fn an_equation_with_a_distance_variable_does_not_solve_to_machine() {
        let (s, [v2, v3], [e4, _]) = linear_two_variables();
        assert!(s.variable_resolution_byte(v3));
        assert!(!s.variable_resolution_byte(v2));
        assert!(!s.solve_to_machine(e4));
    }

    #[test]
    #[should_panic(expected = "the solve of an inequality (0x45b7d0)")]
    fn the_solve_stops_at_an_inequality_and_continues_with_a_non_linear_equation() {
        let (mut s, _, [e4, _]) = linear_two_variables();
        s.e_nodes[e4].equation.kind = EType::NON_LINEAR;
        s.stop_at_equation_solve();
        s.e_nodes[e4].equation.kind = EType::INEQUALITY;
        s.stop_at_equation_solve();
    }

    #[test]
    fn a_free_variable_with_no_equation_keeps_its_value() {
        let mut s = system();
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let _ = s.app.take_log();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let log = s.app.take_log();
        assert!(log.iter().all(|l| !l.starts_with("variable_new")), "{log:?}");
        assert_eq!(s.variable_value(v), 1.0);
        assert_eq!(s.g_nodes[v].resolvable_type, 4);
    }

    /// A second solve with no change takes the incremental path of `prepare` (0x6413f0), as step 1481 of
    /// `x2_comsol_fillet` does: `inter_eq_current` copies the statuses of each e node, and the compute gives the same
    /// values with no callback of a value or a status. A `DCM_reset` before the solve (as COMSOL does) gives the full
    /// path.
    #[test]
    fn a_second_solve_with_no_change_takes_the_incremental_path() {
        let (mut s, [v2, v3], [e4, e7]) = linear_two_variables();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        s.reset_manager(false, true);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let p = s.partition_of_e(e4);
        assert_eq!(s.partitions[p].last_command, 1);
        let _ = s.app.take_log();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        assert_ne!(
            s.partitions[p].last_command, 1,
            "the incremental path writes the command"
        );
        let log = s.app.take_log();
        assert!(
            log.iter()
                .all(|l| !l.starts_with("variable_new") && !l.contains("_status(")),
            "{log:?}"
        );
        assert_eq!((s.variable_value(v2), s.variable_value(v3)), (6.0, 3.0));
        for e in [e4, e7] {
            let node = &s.e_nodes[e];
            assert_eq!((node.stored_status[1], node.previous_status[0]), (node.s_status[0], 11));
        }
    }

    /// A free variable 2 in two linear equations 4 (v − 3 = 0) and 7 (v − 4 = 0): the variable has two active cf
    /// nodes, thus it does not resolve. The numeric subdiagram of the variable has n = 1 and m = 2, and its two
    /// equation rows (0xac8e20) do not agree: the variable and the two equations get the public status 3.
    #[test]
    fn a_variable_in_two_equations_is_over_defined() {
        let mut s = system();
        s.app.equations.insert(4, (0, -3.0));
        s.app.equations.insert(7, (0, -4.0));
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let e4 = s.add_equation(AppPtr::from_addr(4)).expect("equation 4");
        s.add_term(AppPtr::from_addr(5), e4, v);
        let e7 = s.add_equation(AppPtr::from_addr(7)).expect("equation 7");
        s.add_term(AppPtr::from_addr(8), e7, v);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        assert_eq!((s.status_v(v), s.status_e(e4), s.status_e(e7)), (3, 3, 3));
    }

    #[test]
    fn the_resets_of_a_variable_the_linear_residual_and_the_thresholds_of_a_distance_variable() {
        let (mut s, [v2, v3], [_, e7]) = linear_two_variables();
        let state = crate::model::view::ApplyState(4);
        s.globals.apply_state = state;
        s.public_variable_set_value(v3, 3.5);
        // The linear residual of e7 (v3 − 3) is (k + offset) + x·c.
        assert_eq!(s.e_residual(e7), (true, 0.5));
        // A distance variable has the linear thresholds, a free variable the angular ones.
        let r = s.globals.resolutions;
        assert_eq!(s.cf_thresholds(v3), (r.linear, s.globals.linear_accuracy));
        assert_eq!(s.cf_thresholds(v2), (r.angular, r.relative));
        // The reset for a compute in the state 4 with the byte +128 set: slot 1 gets −t (t = 3.5 − 5), and slot 0
        // becomes 0. Thus the read gives 5 − t (0x59a045 thru 0x59a009).
        s.public_variable_mut(v3).undo_for_dynamic = true;
        s.variable_g_reset_for_compute(v3);
        assert_eq!(s.variable_value(v3), 6.5);
        assert_eq!(s.g_nodes[v3].t_status[state.slot()], TStatus::Exact);
        // The initialise for the resolve clears the transforms, then writes the value of the state.
        s.public_variable_set_value(v3, 4.0);
        s.variable_g_initialise_for_resolve(v3);
        assert_eq!(s.public_variable(v3).transforms, [0.0; 5]);
        assert_eq!(s.variable_value(v3), 5.0);
    }

    #[test]
    #[should_panic(expected = "an inequality equation object of a DCM2_e_node")]
    fn mark_resolved_stops_at_an_inequality_at_the_head() {
        let (mut s, [v2, _], [e4, _]) = linear_two_variables();
        s.e_nodes[e4].equation.kind = EType::INEQUALITY;
        let _ = s.public_variable_mark_resolved(v2);
    }

    /// The bounds of a variable with option 10420 off: the least maximum and the largest minimum of its inequality e
    /// nodes. A variable with no inequality e node has no bound.
    #[test]
    fn the_bounds_of_a_variable_come_from_its_inequality_e_nodes() {
        use crate::system::e_node::{Bounds, EClass};
        let (mut s, [v2, v3], [e4, e7]) = linear_two_variables();
        let _ = s
            .globals
            .options
            .set_key(crate::options::keys::BLOCK_OLD_INEQUALITIES, 0, || false);
        assert_eq!(s.variable_bounds(v2), (None, None));
        for (e, minimum, maximum) in [(e4, -3.25, 1.0), (e7, -4.0, -2.75)] {
            s.e_nodes[e].class = EClass::Inequality;
            s.e_nodes[e].equation.kind = EType::INEQUALITY;
            s.e_nodes[e].equation.bounds = Bounds {
                has_minimum: true,
                has_maximum: true,
                minimum,
                maximum,
            };
        }
        assert_eq!(s.variable_bounds(v2), (Some(-3.25), Some(1.0)));
        // The variable 3 is in the two e nodes: the largest minimum and the least maximum.
        assert_eq!(s.variable_bounds(v3), (Some(-3.25), Some(-2.75)));
    }

    /// An e node at the head that depends on an inequality (the bit 0 of +228) gives the level 0, also for a linear
    /// equation.
    #[test]
    fn mark_resolved_gives_0_for_an_equation_that_depends_on_an_inequality() {
        let (mut s, [v2, _], [e4, _]) = linear_two_variables();
        s.e_nodes[e4].depends_on_inequality = true;
        assert_eq!(s.public_variable_mark_resolved(v2), 0);
    }

    #[test]
    fn the_jiggle_moves_a_free_variable_and_not_a_fixed_one() {
        let (mut s, [v2, _], _) = linear_two_variables();
        let mut jiggler = Jiggler::new(10);
        s.globals.apply_state = crate::model::view::ApplyState(5);
        let before = s.variable_value(v2);
        assert!(s.public_variable_jiggle(v2, &mut jiggler, 1.0, true));
        assert_ne!(s.variable_value(v2), before);
        s.g_nodes[v2].fixed = FixedState::FIXED;
        assert!(!s.public_variable_jiggle(v2, &mut jiggler, 1.0, true));
    }

    #[test]
    fn a_variable_gives_its_freedom_and_each_active_equation_counts_one() {
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let e4 = s.add_equation(AppPtr::from_addr(4)).expect("equation 4");
        let e7 = s.add_equation(AppPtr::from_addr(7)).expect("equation 7");
        assert_eq!(s.add_term(AppPtr::from_addr(5), e4, v2), 1);
        assert_eq!(s.public_variable_fixed_freedoms(v2), (1, 0));
        let p = s.partition_of_e(e4);
        assert_eq!(s.active_equation_count(p), 1);
        // An e node with no term is active. A passive newest term makes the e node passive.
        assert!(s.e_node_active(e7));
        s.e_nodes[e4].terms[0].passive = true;
        assert!(!s.e_node_active(e4));
        assert_eq!(s.active_equation_count(p), 0);
    }
}
