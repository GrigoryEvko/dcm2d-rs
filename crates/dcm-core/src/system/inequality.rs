//! The inequality e nodes in the solve (task C.1kz): the dependents of an inequality, its threshold, and the guards of
//! the readers that the port does not have yet.
//!
//! `DCM2_idimension_system::initialise_nodes` (0x640540) calls `DCM2_e_node_list::mark_inequality_dependents`
//! (0x72f430) at the end of the initialise. Slot 162 (`mark_dependents`) of a `DCM2_inequality_e_node` (0x65afb0) and of
//! a `DCM2_linear_inequality_e_node` (0x65b030) writes the threshold, sets the bit 0 of the flag word +228 of the e
//! node, and marks the v nodes of the variable (`DCM2_variable_g_node::propagate_depends_on_inequality`, 0xb7f250).
//! The base slot (`DCM2_e_node::mark_dependents`, 0x458200) does nothing.

use dcm_frustum::app::Application;

use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::e_node::{EClass, ENode, EType};
use crate::system::nodes::{GNode, VNode};
use crate::system::variable_solve::Cf;
use crate::system::{Partition, System};

/// The internal status 2 (`NOT_RESOLVABLE`) of the nodes of a contradiction.
const STATUS_2: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_e_node_list::mark_inequality_dependents()` (0x72f430): slot 162 of each e node of the e node list
    /// (+184) of `p`, from the head. O(e·t) in the e nodes and the cf nodes that the marks reach.
    pub(crate) fn mark_inequality_dependents(&mut self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
            self.mark_dependents(e);
        }
    }

    /// Slot 162 (`mark_dependents`) of the e node `e`. O(t) in the cf nodes that the marks reach.
    ///
    /// For an e node with a term (the stack +240 is not empty), with the variable v of the newest term:
    ///
    /// - `DCM2_inequality_e_node` (0x65afb0): the threshold (+296) is the linear accuracy of the g2 globals (+88) for a
    ///   distance variable (the byte +552 of v), else the relative tolerance of the manager globals (+104).
    /// - `DCM2_linear_inequality_e_node` (0x65b030): the threshold is the angular resolution (manager globals +96) for
    ///   an angle equation (slot 153), else the linear resolution (+88).
    ///
    /// Then the bit 0 of +228 of the e node, and `propagate_depends_on_inequality` of v. The flag +304 does not change.
    /// An equation of the base class does nothing.
    fn mark_dependents(&mut self, e: Id<ENode>) {
        let node = &self.e_nodes[e];
        let Some(term) = node.terms.first() else {
            return;
        };
        let v = term.variable;
        let r = &self.globals.resolutions;
        let threshold = match node.class {
            EClass::Equation => return,
            EClass::Inequality => {
                if self.public_distance_variable(v) {
                    self.globals.linear_accuracy
                } else {
                    r.relative
                }
            }
            EClass::LinearInequality => {
                if self.inequality_angle_equation(e) {
                    r.angular
                } else {
                    r.linear
                }
            }
        };
        let node = &mut self.e_nodes[e];
        node.depends_on_inequality = true;
        node.threshold.set(threshold);
        self.propagate_depends_on_inequality(v);
    }

    /// `DCM2_variable_g_node::propagate_depends_on_inequality()` (0xb7f250): each active cf node of the cf list (+344,
    /// the count +16 from the head) whose owner does not have the bit 0 of +228 gives the owner the bit. An owner that
    /// is an e node (slot 4) then marks the variable of each term of its stack, from the index 0 (slot 310 of the g
    /// node of the term; a geometry term marks nothing). O(t) in the cf nodes that the marks reach.
    pub(crate) fn propagate_depends_on_inequality(&mut self, v: Id<GNode>) {
        if !self.is_public_variable(v) {
            return;
        }
        for cf in self.active_cfs(v) {
            match cf {
                Cf::Dimension(d) => self.d_nodes[d].depends_on_inequality = true,
                Cf::Radius(r) => self.r_nodes[r].depends_on_inequality = true,
                Cf::Equation(e) => {
                    if self.e_nodes[e].depends_on_inequality {
                        continue;
                    }
                    self.e_nodes[e].depends_on_inequality = true;
                    let variables: Vec<Id<GNode>> = self.e_nodes[e].terms.iter().map(|t| t.variable).collect();
                    for g in variables {
                        if self.is_public_variable(g) {
                            self.propagate_depends_on_inequality(g);
                        }
                    }
                }
            }
        }
    }

    /// `DCM2_variable_g_node::n_active_coefficients_collapsing_inequalities()` (0xb7c610): the count of the active cf
    /// nodes of the cf list (+344) of `v`, where all the inequality e nodes (slot 160) together count 1. O(t).
    #[must_use]
    pub fn n_active_collapsing_inequalities(&self, v: Id<GNode>) -> usize {
        let mut inequalities = 0;
        let mut count = 0;
        for cf in self.active_cfs(v) {
            if matches!(cf, Cf::Equation(e) if self.e_nodes[e].class.inequality()) {
                inequalities += 1;
                if inequalities > 1 {
                    continue;
                }
            }
            count += 1;
        }
        count
    }

    /// Slot 153 (`angle_equation`) of an inequality e node. A `DCM2_inequality_e_node` (0x65aeb0) gives `true` if the
    /// variable of its newest term has angular freedoms (slot 83, `DCM2_variable_g_node::angular_freedoms`, 0xb7c2b0:
    /// the v node of the variable is an angle). O(1). The slot of a `DCM2_linear_inequality_e_node` is the base
    /// `DCM2_e_node::angle_equation` (0x458c70, [`Self::angle_equation`], read in the vtable with `gdb`): slot 7 of the
    /// equation object (`DCM2_linear_inequality::linear_expression`, 0x45d950, gives 1) and slot 41 of each cf node of
    /// the stack. O(t).
    #[must_use]
    pub fn inequality_angle_equation(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        if node.class == EClass::LinearInequality {
            return self.angle_equation(e);
        }
        node.terms
            .first()
            .is_some_and(|term| self.is_public_variable(term.variable) && self.public_variable(term.variable).kind == 1)
    }

    /// Stop at a reader of the bit 0 of +228 of the d nodes that the port does not have (the resolvable functions of
    /// the sets, the ladders, and the symmetric pairs), if a d node of the partition of `g` has the bit. O(d).
    ///
    /// # Panics
    ///
    /// If a d node of the partition of `g` depends on an inequality.
    #[track_caller]
    pub(crate) fn stop_at_marked_partition(&self, g: Id<GNode>, reader: &str, address: u32) {
        // The test of the marks comes first: a node of these readers can be in a list with no partition (for example
        // a member of an internal set), whose partition the port does not look up.
        if !self.d_nodes.iter().any(|(_, node)| node.depends_on_inequality) {
            return;
        }
        let p = self.partition_of(g);
        let marked = self
            .d_nodes
            .iter()
            .any(|(d, node)| node.depends_on_inequality && self.partition_of_d(d) == p);
        assert!(
            !marked,
            "{reader} ({address:#x}) in a partition with a d node that depends on an inequality (the bit 0 of +228) \
             comes with task C.1kz"
        );
    }

    /// `DCM2_variable_g_node::inequality_variable()` (0xb7e380): `true` if an active cf node of the cf list (+344) of
    /// the public variable `v` belongs to an inequality e node (slot 160). O(t).
    #[must_use]
    pub fn inequality_variable(&self, v: Id<GNode>) -> bool {
        self.is_public_variable(v)
            && self
                .active_cfs(v)
                .into_iter()
                .any(|cf| matches!(cf, Cf::Equation(e) if self.e_nodes[e].class.inequality()))
    }

    /// `DCM2_variable_g_node::simple_inequality_variable()` (0xb7ed30) of the public variable `v`. O(t).
    ///
    /// The cf list (+344) must have the count 2 (+16, the active cf nodes). The walk goes over each cf node of the
    /// list from the head, also the passive ones after the count (the `do`/`while` loop until the head): the last cf
    /// node of an inequality e node, and the last other cf node. Measured with `gdb` in the ineq session 2853: the
    /// distance variable of a `DCM_add_vd` with an equation and an inequality has the count 2 and the passive cf node
    /// of its d node at the tail, and the result is `true` by the d node. Then by the owner of the other cf node:
    ///
    /// - A d node (slot 24): `true` if no end of the d node is an alias parametric.
    /// - An e node (slot 32): `true` if each other term of the e node is a variable (slot 2472) that is not an
    ///   inequality variable ([`Self::inequality_variable`]).
    /// - An r node: `true`.
    #[must_use]
    pub fn simple_inequality_variable(&self, v: Id<GNode>) -> bool {
        if !self.is_public_variable(v) {
            return false;
        }
        let cfs = self.public_cf_list(v);
        if cfs.iter().filter(|&&(_, passive)| !passive).count() != 2 {
            return false;
        }
        let mut inequality = None;
        let mut other = None;
        for (cf, _) in cfs {
            match cf {
                Cf::Equation(e) if self.e_nodes[e].class.inequality() => inequality = Some(cf),
                _ => other = Some(cf),
            }
        }
        let (Some(_), Some(other)) = (inequality, other) else {
            return false;
        };
        match other {
            Cf::Dimension(d) => {
                let [h1, h2] = self.d_nodes[d].bonds;
                !self.an_alias_parametric(self.bonds[h1].g_node) && !self.an_alias_parametric(self.bonds[h2].g_node)
            }
            Cf::Equation(e) => self.e_nodes[e]
                .terms
                .iter()
                .filter(|term| term.variable != v)
                .all(|term| self.is_public_variable(term.variable) && !self.inequality_variable(term.variable)),
            Cf::Radius(_) => true,
        }
    }

    /// `DCM2_process_rigid_inequalities(global_data, unknown_list)` (0xa3dd00, line 694 of `prune_overconstrained`):
    /// the rule of the rigid linear inequalities on one variable. A result `true` starts the rules again. O(n·t²) in
    /// the nodes of the unknown list and the cf nodes of a variable.
    ///
    /// With no variable g node (the global data +8), the result is `false`. Else, for each variable of the unknown list
    /// (+56) from the head that does not have the status 2, the walk of the active cf nodes of its cf list (+344)
    /// reads each e node E that is a `DCM2_linear_inequality_e_node`: slots 155 (`linear_expression`) and 160
    /// (`inequality`) give 1, and its rigid flag (+232 bit 0, `i_am_rigid`) is set. E must be active (0x45a690), and
    /// each other term of E must be passive. The coefficient c of the variable and the value r of
    /// `required_value` (slot 94) of E then give a bound:
    ///
    /// - c < −t (`ja`) is an upper bound, and the rule keeps the smallest r: `jbe(old, r)` keeps the old bound.
    /// - c > t (`ja`) is a lower bound, and the rule keeps the largest r: `jbe(r, old)` keeps the old bound.
    ///
    /// The tolerance t is the relative tolerance (manager globals +104) for an angle equation (slot 153, the base
    /// `DCM2_e_node::angle_equation`, 0x458c70), else the linear accuracy (g2 globals +88). Each e node that the rule
    /// does not keep goes onto a stack.
    ///
    /// With an upper bound U and a lower bound L, and `jbe(U − L, −a)` (a is the manager globals +88 for the byte +552
    /// of the variable, else +96), the bounds contradict: the two e nodes, the e nodes of the stack (from the top),
    /// the variable, and the v node of the variable (`cf_of_variable_v`, 0xb7c300) get the status 2. Else
    /// `DCM2_e_node::prune(14)` (0x458580) of each e node of the stack, from the top, makes its terms passive
    /// (`DCM2_ap_node::passify`) and gives it the status 11. A contradiction or a prune gives the result `true`.
    ///
    /// Measured with `gdb` in the ineq session 2314: the rule gives the status 2 to the variable 18 with the bounds
    /// 18 ≤ 2.75 and 18 ≥ 3.5, and `not_resolvable` (0xab9bb0) then rejects each subdiagram of the variable.
    pub(crate) fn process_rigid_inequalities(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.variables == 0 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        let mut result = false;
        for v in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            // Slot 310 (`variable_g`). A term of an e node is always a public variable (`can_i_add`), thus the walk of
            // the cf list of a different variable finds no e node.
            if !self.is_public_variable(v) || self.s_status(v) == STATUS_2 {
                continue;
            }
            let mut upper: Option<(Id<ENode>, f64)> = None;
            let mut lower: Option<(Id<ENode>, f64)> = None;
            let mut stack: Vec<Id<ENode>> = Vec::new();
            for cf in self.active_cfs(v) {
                let Cf::Equation(e) = cf else {
                    continue;
                };
                let node = &self.e_nodes[e];
                if node.class != EClass::LinearInequality
                    || !self.e_node_active(e)
                    || node.terms.iter().any(|term| !term.passive && term.variable != v)
                {
                    continue;
                }
                let coefficient = self.term_of(e, v).value;
                let Some(value) = self.linear_required_value(e, v) else {
                    continue;
                };
                let tolerance = if self.e_angle_equation(e) {
                    self.globals.resolutions.relative
                } else {
                    self.globals.linear_accuracy
                };
                let (slot, keep_old) = if -tolerance > coefficient {
                    (&mut upper, jbe as fn(f64, f64) -> bool)
                } else if coefficient > tolerance {
                    (&mut lower, (|old, new| jbe(new, old)) as fn(f64, f64) -> bool)
                } else {
                    continue;
                };
                match *slot {
                    Some((_, old)) if keep_old(old, value) => stack.push(e),
                    Some((old_e, _)) => {
                        stack.push(old_e);
                        *slot = Some((e, value));
                    }
                    None => *slot = Some((e, value)),
                }
            }
            if let (Some((u, u_value)), Some((l, l_value))) = (upper, lower) {
                let resolutions = &self.globals.resolutions;
                let a = if self.variable_resolution_byte(v) {
                    resolutions.linear
                } else {
                    resolutions.angular
                };
                if jbe(u_value - l_value, -a) {
                    self.set_e_status(u, STATUS_2);
                    self.set_e_status(l, STATUS_2);
                    for &e in stack.iter().rev() {
                        self.set_e_status(e, STATUS_2);
                    }
                    self.set_node_status(v, STATUS_2);
                    match self.public_variable(v).dimension {
                        Some(VNode::D(d)) => self.set_d_status(d, STATUS_2),
                        Some(VNode::R(r)) => self.set_r_status(r, STATUS_2),
                        None => {}
                    }
                    result = true;
                    continue;
                }
            }
            for &e in stack.iter().rev() {
                self.prune_e_node(e);
                result = true;
            }
        }
        result
    }

    /// `DCM2_e_node::prune(status)` (slot 58, 0x458580): `DCM2_ap_node::passify` of each term of the stack (+240),
    /// from the start, then the status 11 (`set_status`, slot 29). The argument does not change the status. O(t).
    fn prune_e_node(&mut self, e: Id<ENode>) {
        for index in 0..self.e_nodes[e].terms.len() {
            self.set_term_cf_passive(e, index, true);
        }
        self.set_e_status(e, crate::system::resolve::RESOLVED);
    }

    /// The test of the manager globals byte +252 (`DCM2_set_linear_inequalities_analytical_resolving`) and option 10420
    /// (block the old inequalities) that the resolve functions do after `any_inequalities` and in `mark_resolved`:
    /// `true` permits the analytical resolve of the linear inequalities. O(1).
    #[must_use]
    pub(crate) fn linear_inequalities_analytical(&self) -> bool {
        self.globals.backdoor.linear_inequalities_analytical
            && self.globals.options.flag(crate::options::keys::BLOCK_OLD_INEQUALITIES)
    }

    /// `DCM2_resolving_util::any_inequalities()` (0x923b50): `true` if the v node (+56) of a bond of the util has the
    /// bit 0 of +228. O(b) in the bonds of the util.
    #[must_use]
    pub(crate) fn util_any_inequalities(&self, u: &crate::system::resolve::ResolvingUtil) -> bool {
        u.bonds
            .iter()
            .any(|&h| self.d_nodes[self.bonds[h].d_node].depends_on_inequality)
    }

    /// `DCM2_h_node::has_associated_inequality()` (0x61dcb0) of the bond `h`: `DCM2_v_node::has_associated_inequality`
    /// (0xb86310) of its d node, which asks the owner (slot 309, `variable_g`) of the cf node +128 of the d node: a
    /// variable that is an inequality variable gives `true`. O(t) in the cf nodes of the variable.
    #[must_use]
    pub fn bond_has_associated_inequality(&self, h: Id<crate::system::nodes::Bond>) -> bool {
        let d = self.bonds[h].d_node;
        self.dimension_variables
            .get(&d)
            .is_some_and(|&v| self.inequality_variable(v))
    }

    /// Slot 155 (`linear_expression`, 0x458170) of the e node `e`: slot 7 of its equation object. A linear equation
    /// (`DCM2_linear_equation`, the types 0 and 3) and a `DCM2_linear_inequality` (0x45d950, the type 4) give `true`.
    /// O(1).
    #[must_use]
    pub fn e_linear_expression(&self, e: Id<ENode>) -> bool {
        matches!(
            self.e_nodes[e].equation.kind,
            EType::LINEAR | EType::RIGID_LINEAR | EType::RIGID_LINEAR_INEQUALITY
        )
    }

    /// `DCM2_e_node::i_am_rigid()` (0x45a820) of the e node `e`: the value that `set_rigid_flag` (0xb862c0) writes into
    /// the bit 0 of the flag word +232. O(t) in the terms.
    ///
    /// 1. Slot 158 (`explicitly_rigid_linear_equation`, 0x4581e0): slot 9 of the equation object. Only
    ///    `DCM2_linear_equation` (0x45d880) gives 1, for the type 3 (`DCM_RIGID_LINEAR_EQUATION`).
    /// 2. Slot 10 of the equation object (`explicitly_rigid_nonlinear_equation`) is the base function 0x45d7a0 in each
    ///    equation class, which gives 0.
    /// 3. With option 10310 (`FINFER_RIGID_EQUATIONS`) on: slot 159 ([`Self::e_implicitly_rigid`]).
    /// 4. Slot 155 (`linear_expression`, [`Self::e_linear_expression`]) and then slot 160 (`inequality`): only a
    ///    `DCM2_linear_inequality_e_node` (the type 4) has the two. The `DCM2_inequality` object of the type 2 is not a
    ///    linear expression.
    ///
    /// Measured with `gdb` in the ineq session 89: each e node of a rigid linear inequality has the word +232 = 0x17 in
    /// `collect_depth_seeds` (0x6398e0).
    #[must_use]
    pub fn e_i_am_rigid(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        if node.equation.kind == EType::RIGID_LINEAR {
            return true;
        }
        if self.globals.options.flag(crate::options::keys::INFER_RIGID_EQUATIONS) && self.e_implicitly_rigid(e) {
            return true;
        }
        self.e_linear_expression(e) && node.class.inequality()
    }

    /// Slot 159 of the e node `e`: `DCM2_e_node::implicitly_rigid_linear_equation()` (0x459120), or 0 for a
    /// `DCM2_inequality_e_node` (0x65af10). O(t) in the terms.
    ///
    /// 1. A system e node (slot 129, `DCM2_e_node::system`, 0x458210: the e node is not in the e node list +184 or the
    ///    dormant list +192 of its partition) gives 0. In the port, these are the e nodes of the system e node list
    ///    (+200).
    /// 2. Slot 154 (`linear_equation`): slot 6 of the equation object, which only `DCM2_linear_equation` (the types 0
    ///    and 3) gives. The `DCM2_linear_inequality` of the type 4 has the base function 0x45d760, which gives 0.
    /// 3. An explicitly rigid equation (slot 158, the type 3) gives 0.
    /// 4. The constant must be fixed (the bit 0 of the flag word +20 of the equation object).
    /// 5. Each term of the stack +240 must have a given number (slot 36 of its cf node, `DCM2_cf_node::number_given`,
    ///    0x2d6310: the coefficient has no application pointer).
    #[must_use]
    pub fn e_implicitly_rigid(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        if node.class == EClass::Inequality {
            return false;
        }
        let system = node.links.list().is_some_and(|list| {
            self.e_owner
                .get(&list)
                .is_some_and(|&p| self.partitions[p].system_equations == Some(list))
        });
        !system
            && node.equation.kind == EType::LINEAR
            && node.equation.flags & 1 != 0
            && node.terms.iter().all(|term| term.app.is_null())
    }

    /// `DCM2_e_node::sum_linear_terms()` (0x459b10) of the linear e node `e`: for each term of the stack (+240) from
    /// the index 0, s = x·c + s with the value x of the variable in the present state and the cached coefficient c,
    /// then `value()` of the equation object (`DCM2_linear_inequality::value`, 0x45c950: +40 plus +24, because the
    /// manager globals byte +146 is 0) plus s. O(t).
    #[must_use]
    pub fn sum_linear_terms(&self, e: Id<ENode>) -> f64 {
        let node = &self.e_nodes[e];
        let state = self.globals.apply_state;
        let mut sum = 0.0;
        for term in &node.terms {
            let x = self.public_variable(term.variable).value_in(state);
            // The original adds (x·c) + s: the same bits as s + (x·c).
            sum += x * term.value;
        }
        (node.equation.constant + node.equation.offset) + sum
    }

    /// `DCM2_linear_inequality_e_node::satisfied(option, k, flag)` (slot 107, 0x65b120): the sum of the linear terms
    /// ([`Self::sum_linear_terms`]) is not less than the negative threshold (`sum >= −t`, false for a NaN). The
    /// threshold has the code of `threshold` (0x65bc80): with the flag +304 clear, the angular resolution for an angle
    /// equation (slot 153), else the linear resolution. O(t).
    #[must_use]
    pub fn linear_inequality_satisfied(&self, e: Id<ENode>) -> bool {
        let sum = self.sum_linear_terms(e);
        sum >= -self.inequality_threshold(e)
    }

    /// `DCM2_linear_inequality_e_node::at_or_outside_bounds()` (0x65bce0): the threshold is not less than the sum of
    /// the linear terms (`t >= sum`, false for a NaN). O(t).
    #[must_use]
    pub fn at_or_outside_bounds(&self, e: Id<ENode>) -> bool {
        let sum = self.sum_linear_terms(e);
        self.inequality_threshold(e) >= sum
    }

    /// `DCM2_variable_g_node::bounds()` (0xb7e4e0) of the public variable `v`. O(t) in the cf nodes.
    ///
    /// The result starts with no bound, the valid flag (+32) set, and the tolerance (+24): the linear resolution
    /// (manager globals +88) for the byte +552 of `v` ([`Self::variable_resolution_byte`]), else the angular resolution
    /// (+96). A variable that is not an inequality variable keeps this result. Else the walk of the active cf nodes of
    /// the cf list (+344) from the head reads each e node with slot 160 (`inequality`):
    ///
    /// - With option 10420 on: the coefficient c of the term. `jbe(|c|, a)` clears the valid flag and stops the walk,
    ///   with a the linear accuracy (g2 globals +88) for the byte +552, else the relative tolerance (manager globals
    ///   +104). Then `required_value` (slot 94) r of the e node: `jbe(c, 0.0)` makes r a maximum (kept if the old
    ///   maximum is more than r), else a minimum (kept if r is more than the old minimum). A failed `required_value`
    ///   adds no bound.
    /// - With option 10420 off: the maximum (slot 18 of the equation object, then `maximum`, 0x65b950) and the minimum
    ///   (slot 17, then `minimum`, 0x65b920) of the `DCM2_inequality`. The result keeps the least maximum and the
    ///   largest minimum (`!has || m < max`, `!has || m > min`).
    #[must_use]
    pub fn variable_bounds_data(&self, v: Id<GNode>) -> VariableBounds {
        let r = &self.globals.resolutions;
        let byte_552 = self.variable_resolution_byte(v);
        let mut bounds = VariableBounds {
            minimum: None,
            maximum: None,
            tolerance: if byte_552 { r.linear } else { r.angular },
            valid: true,
        };
        if !self.inequality_variable(v) {
            return bounds;
        }
        let small = if byte_552 {
            self.globals.linear_accuracy
        } else {
            r.relative
        };
        let linear = self.globals.options.flag(crate::options::keys::BLOCK_OLD_INEQUALITIES);
        for cf in self.active_cfs(v) {
            let Cf::Equation(e) = cf else {
                continue;
            };
            let node = &self.e_nodes[e];
            if !node.class.inequality() {
                continue;
            }
            if linear {
                let c = self.term_of(e, v).value;
                if jbe(c.abs(), small) {
                    bounds.valid = false;
                    return bounds;
                }
                let Some(value) = self.linear_required_value(e, v) else {
                    continue;
                };
                if jbe(c, 0.0) {
                    if bounds.maximum.is_none_or(|m| m > value) {
                        bounds.maximum = Some(value);
                    }
                } else if bounds.minimum.is_none_or(|m| value > m) {
                    bounds.minimum = Some(value);
                }
                continue;
            }
            let limits = node.equation.bounds;
            if let Some(m) = limits.maximum()
                && bounds.maximum.is_none_or(|x| x > m)
            {
                bounds.maximum = Some(m);
            }
            if let Some(m) = limits.minimum()
                && bounds.minimum.is_none_or(|x| m > x)
            {
                bounds.minimum = Some(m);
            }
        }
        bounds
    }

    /// `DCM2_variable_g_node::compute_value_from_inequalities(a1, &value)` (0xb7e7c0, read in the disassembly) of the
    /// public variable `v`. The result is `false` for bounds that are not valid or that contradict. O(t).
    ///
    /// 1. [`Self::variable_bounds_data`]. A result that is not valid gives `false`.
    /// 2. A minimum and a maximum with `jbe(max, min)` and `jbe(tol, |max − min|)` contradict: `false`.
    /// 3. Without `a1` (the normal pass), a dimension variable measures its v node (`measure_value_from_vnode`,
    ///    0xb7d030, [`Self::variable_measure`]), and a measure that does not fail replaces the value.
    /// 4. A minimum more than the value (`ja`) replaces it. Else a maximum gives `minsd(max, value)`.
    pub fn compute_value_from_inequalities(&mut self, v: Id<GNode>, a1: bool, value: &mut f64) -> bool {
        let bounds = self.variable_bounds_data(v);
        if !bounds.valid {
            return false;
        }
        if let (Some(min), Some(max)) = (bounds.minimum, bounds.maximum)
            && jbe(max, min)
            && jbe(bounds.tolerance, (max - min).abs())
        {
            return false;
        }
        if !a1 && let Some(measured) = self.variable_measure(v) {
            *value = measured;
        }
        if let Some(min) = bounds.minimum
            && min > *value
        {
            *value = min;
            return true;
        }
        if let Some(max) = bounds.maximum {
            *value = crate::branch::minsd(max, *value);
        }
        true
    }

    /// `DCM2_variable_g_node::compute_with_inequalities(args)` (0xb7e910) of the public variable `v`: the value of a
    /// variable that `mark_resolved` (0xb7c840) resolved at the level 2 with its inequalities. The result is `true` if
    /// the variable is solved. O(t).
    ///
    /// 1. No active cf node, or a failure of [`Self::compute_value_from_inequalities`] (with `a1` the opposite of the
    ///    normal pass, and the value of the present state), gives the t status 0 and `false`.
    /// 2. An incremental compute marks the node (`mark_incremental`).
    /// 3. Slot 367 (`out_of_range`) is the base function (0x287b80), thus `set_value(value, false, false)` and the
    ///    result `true`.
    /// 4. `restore_graph` (0xb7bd80): `activate_transient_bonds` (slot 214), then the status 11 becomes 13.
    pub fn compute_with_inequalities(&mut self, v: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        let k = self.globals.apply_state.slot();
        let mut value = self.public_variable(v).value_in(self.globals.apply_state);
        if self.active_cfs(v).is_empty() || !self.compute_value_from_inequalities(v, !args.normal_pass, &mut value) {
            self.g_nodes[v].t_status[k] = crate::model::status::TStatus::Failed;
            return false;
        }
        if args.incremental {
            self.mark_incremental(v);
        }
        self.public_variable_set_value(v, value);
        self.public_variable_activate_transient_bonds(v);
        if self.s_status(v) == crate::system::resolve::RESOLVED {
            self.set_node_status(v, NodeStatus::UnderDefined as i32);
        }
        true
    }
}

/// The result object of `DCM2_variable_g_node::bounds()` (0xb7e4e0): the bytes +0 and +1 (a minimum and a maximum),
/// the doubles +8 and +16, the tolerance +24, and the valid flag +32.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct VariableBounds {
    /// The largest minimum (+8 with the byte +0)
    pub minimum: Option<f64>,
    /// The least maximum (+16 with the byte +1)
    pub maximum: Option<f64>,
    /// The tolerance of the contradiction test (+24)
    pub tolerance: f64,
    /// The valid flag (+32): a coefficient near 0.0 clears it
    pub valid: bool,
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::numeric::subdiagram::Subdiagram;
    use crate::options::keys;
    use crate::system::e_node::EType;
    use crate::system::test_app::TestApp;

    /// Two free variables 2 and 3, the linear equation 4 (v2 − 2·v3), and the inequalities 8 and 9 (the type 2).
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 1.0), (3, 5.0)]);
        app.equations.insert(4, (0, 0.0));
        app.equations.insert(8, (EType::INEQUALITY.0, 0.0));
        app.equations.insert(9, (EType::INEQUALITY.0, 0.0));
        app.coefficients.extend([(5, 1.0), (6, -2.0)]);
        app.bounds.insert(8, (Some(0.0), None));
        app.bounds.insert(9, (None, Some(4.0)));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let _ = s.globals.options.set_key(keys::BLOCK_OLD_INEQUALITIES, 0, || false);
        s
    }

    /// `simple_inequality_variable` (0xb7ed30) needs two active cf nodes: one of an inequality, and one other. The
    /// other variables of a linear equation must not be inequality variables.
    #[test]
    fn a_simple_inequality_variable_has_one_inequality_and_one_other_cf_node() {
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let v3 = s.add_free_variable(AppPtr::from_addr(3));
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, v2), 1);
        assert_eq!(s.add_term(AppPtr::from_addr(6), e, v3), 1);
        assert!(!s.inequality_variable(v2) && !s.simple_inequality_variable(v2));
        let a = s.add_equation(AppPtr::from_addr(8)).expect("an inequality");
        assert_eq!(s.add_term(AppPtr::from_addr(10), a, v2), 1);
        assert!(s.inequality_variable(v2) && s.simple_inequality_variable(v2));
        // An inequality on v3 makes v3 an inequality variable, thus v2 is not simple.
        let b = s.add_equation(AppPtr::from_addr(9)).expect("an inequality");
        assert_eq!(s.add_term(AppPtr::from_addr(11), b, v3), 1);
        assert!(!s.simple_inequality_variable(v2));
    }

    /// The inequality row functions read the bounds with the threshold (the linear resolution for a variable that is
    /// not an angle): the minimum 0.0 of v2 = 1.0 is not active, and the maximum 4.0 of v3 = 5.0 is active with the
    /// residual 1.0 and the derivative 1.0. The not-simplex tracker adds the active row after the rows of the list
    /// +304, and a second update with no change gives 0.
    #[test]
    fn the_inequality_rows_and_the_tracker() {
        use crate::numeric::inequality_row::InequalityRow;
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let v3 = s.add_free_variable(AppPtr::from_addr(3));
        let a = s.add_equation(AppPtr::from_addr(8)).expect("an inequality");
        assert_eq!(s.add_term(AppPtr::from_addr(10), a, v2), 1);
        let b = s.add_equation(AppPtr::from_addr(9)).expect("an inequality");
        assert_eq!(s.add_term(AppPtr::from_addr(11), b, v3), 1);
        let t = s.globals.resolutions.linear;
        assert_eq!(s.inequality_threshold(a).to_bits(), t.to_bits());
        let (row_a, row_b) = (InequalityRow::new(0, a, false), InequalityRow::new(1, b, false));
        assert!(!s.inequality_row_active(&row_a) && s.inequality_row_active(&row_b));
        assert_eq!((s.inequality_residual(a), s.inequality_residual(b)), (0.0, 1.0));
        assert_eq!(
            (
                s.inequality_derivative_value(a, 1.0),
                s.inequality_derivative_value(b, 5.0)
            ),
            (0.0, 1.0)
        );
        assert!(s.inequality_satisfied(a) && !s.inequality_satisfied(b));
        assert!(s.inequality_row_solved(&row_a, &[], t) && !s.inequality_row_solved(&row_b, &[], t));
        let mut sub = Subdiagram::new(v2, false);
        sub.n = 1;
        sub.inequality_rows = vec![row_a, row_b];
        assert_eq!(s.update_inequalities(&mut sub, &[], true), 1);
        assert_eq!(sub.m, 1);
        let added = sub.inequality_rows[1];
        assert_eq!((added.number, added.num_rows, added.included), (0, 1, true));
        assert_eq!(sub.inequality_rows[0].num_rows, -1);
        assert_eq!(s.update_inequalities(&mut sub, &[], true), 0);
        // More rows than unknowns give 2.
        sub.n = 0;
        assert_eq!(s.update_inequalities(&mut sub, &[], true), 2);
    }

    /// The flag +304 of the threshold: the first read replaces a value of `mark_dependents` with the linear
    /// resolution, and a value that `mark_dependents` writes after the first read stays (the second evaluate of the
    /// ineq session 2913 reads 10ε).
    #[test]
    fn the_threshold_keeps_a_later_value_of_mark_dependents() {
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let a = s.add_equation(AppPtr::from_addr(8)).expect("an inequality");
        assert_eq!(s.add_term(AppPtr::from_addr(10), a, v2), 1);
        let linear = s.globals.resolutions.linear;
        let relative = s.globals.resolutions.relative;
        s.e_nodes[a].threshold.set(relative);
        assert_eq!(s.inequality_threshold(a).to_bits(), linear.to_bits());
        s.e_nodes[a].threshold.set(relative);
        assert_eq!(s.inequality_threshold(a).to_bits(), relative.to_bits());
    }

    /// A free variable 2 with three rigid linear inequalities (option 10420 on): 20 gives v ≤ 2.75, 21 gives v ≥ 3.5,
    /// and 22 gives v ≤ 3.0. The terms are 30, 31, and 32. `inequalities` selects the e nodes to add, in that order.
    fn rigid_system(inequalities: &[usize]) -> (System<TestApp>, Id<GNode>, Vec<Id<ENode>>) {
        let mut app = TestApp::default();
        app.variables.borrow_mut().insert(2, 3.0);
        let rows = [(20, 2.75, -1.0), (21, -3.5, 1.0), (22, 3.0, -1.0)];
        for &(e, constant, coefficient) in &rows {
            app.equations.insert(e, (EType::RIGID_LINEAR_INEQUALITY.0, constant));
            app.coefficients.insert(e + 10, coefficient);
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let _ = s.globals.options.set_key(keys::BLOCK_OLD_INEQUALITIES, 1, || false);
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let mut nodes = Vec::new();
        for &k in inequalities {
            let (e, _, _) = rows[k];
            let node = s.add_equation(AppPtr::from_addr(e)).expect("a linear inequality");
            assert_eq!(s.add_term(AppPtr::from_addr(e + 10), node, v), 1);
            nodes.push(node);
        }
        let p = s.partition_of(v);
        s.partitions[p].global_data.variables = 1;
        (s, v, nodes)
    }

    /// The internal status of `e` in the slot of the present state.
    fn e_status(s: &System<TestApp>, e: Id<ENode>) -> i32 {
        s.e_nodes[e].s_status[crate::system::edit::status_slot(s.globals.apply_state.0)]
    }

    /// `DCM2_process_rigid_inequalities` (0xa3dd00): the bounds v ≤ 2.75 and v ≥ 3.5 contradict. The three e nodes
    /// (also the looser upper bound 22 on the stack) and the variable get the status 2, and the result is `true`.
    #[test]
    fn contradicting_rigid_inequalities_give_the_status_2() {
        let (mut s, v, nodes) = rigid_system(&[0, 1, 2]);
        let p = s.partition_of(v);
        assert!(s.process_rigid_inequalities(p));
        assert_eq!(s.s_status(v), STATUS_2);
        for &e in &nodes {
            assert_eq!(e_status(&s, e), STATUS_2);
        }
        // The variable has the status 2, thus a second call skips it.
        assert!(!s.process_rigid_inequalities(p));
    }

    /// Two upper bounds and no lower bound: the rule keeps the smaller bound (20) and prunes the other (22) with
    /// `DCM2_e_node::prune` (0x458580): its term becomes passive, and it gets the status 11. With no variable count
    /// (the global data +8), the rule does nothing.
    #[test]
    fn the_looser_of_two_upper_bounds_is_pruned() {
        let (mut s, v, nodes) = rigid_system(&[0, 2]);
        let p = s.partition_of(v);
        s.partitions[p].global_data.variables = 0;
        assert!(!s.process_rigid_inequalities(p));
        s.partitions[p].global_data.variables = 1;
        assert!(s.process_rigid_inequalities(p));
        assert!(!s.e_nodes[nodes[0]].terms[0].passive && s.e_nodes[nodes[1]].terms[0].passive);
        assert_eq!(e_status(&s, nodes[1]), crate::system::resolve::RESOLVED);
        assert_ne!(s.s_status(v), STATUS_2);
        // The pruned e node is passive now, thus a second call has no stack.
        assert!(!s.process_rigid_inequalities(p));
    }

    /// `just_angles` (0xab8a00) reads the e records of the v array: an e record is not a d node, thus the result is
    /// `false` (found in the session 2447 of the profile `ineq`: a variable with two inequalities and no row).
    #[test]
    fn an_e_record_is_not_an_angle() {
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let a = s.add_equation(AppPtr::from_addr(8)).expect("an inequality");
        let mut sub = Subdiagram::new(v2, false);
        assert!(s.just_angles(&sub));
        sub.equations.push(a);
        assert!(!s.just_angles(&sub));
    }

    /// The free variable 9 of the ineq session 3161 with the linear inequality 10 (v − 1.25 ≥ 0). Measured with `gdb`
    /// in `compute_value_from_inequalities` (0xb7e7c0): the normal pass gets −0.75 (0xbfe8000000000000) and writes
    /// the minimum 1.25 (0x3ff4000000000000). The jiggled pass (a1 = 1) gets 0x3ff40185f9ee5fd0, which is inside the
    /// bound, and keeps it. `compute_with_inequalities` (0xb7e910) then writes the value and the status 13.
    #[test]
    fn compute_with_inequalities_writes_the_bound_of_the_original() {
        let mut app = TestApp::default();
        app.variables.borrow_mut().insert(9, -0.75);
        app.equations.insert(10, (EType::RIGID_LINEAR_INEQUALITY.0, -1.25));
        app.coefficients.insert(11, 1.0);
        let mut s = System::new(app, 1.0e-10, 10000.0);
        let _ = s.globals.options.set_key(keys::BLOCK_OLD_INEQUALITIES, 1, || false);
        let v = s.add_free_variable(AppPtr::from_addr(9));
        let e = s.add_equation(AppPtr::from_addr(10)).expect("a linear inequality");
        assert_eq!(s.add_term(AppPtr::from_addr(11), e, v), 1);
        let bounds = s.variable_bounds_data(v);
        assert_eq!((bounds.minimum, bounds.maximum, bounds.valid), (Some(1.25), None, true));
        let mut args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        s.set_node_status(v, crate::system::resolve::RESOLVED);
        assert!(s.compute_with_inequalities(v, &args));
        let value = s.public_variable(v).value_in(s.globals.apply_state);
        assert_eq!(value.to_bits(), 0x3ff4_0000_0000_0000);
        assert_eq!(s.s_status(v), NodeStatus::UnderDefined as i32);
        let jiggled = f64::from_bits(0x3ff4_0185_f9ee_5fd0);
        s.public_variable_set_value(v, jiggled);
        args.normal_pass = false;
        assert!(s.compute_with_inequalities(v, &args));
        let value = s.public_variable(v).value_in(s.globals.apply_state);
        assert_eq!(value.to_bits(), jiggled.to_bits());
    }

    /// `compute_value_from_inequalities` (0xb7e7c0): the bounds v ≤ 2.75 and v ≥ 3.5 contradict, thus the result is
    /// `false`. The bounds v ≥ 3.5 and v ≤ 3.0 also contradict. A value below the only minimum gets the minimum, and a
    /// value above the only maximum gets the maximum (`minsd`). A failure of `compute_with_inequalities` gives the t
    /// status 0.
    #[test]
    fn compute_value_from_inequalities_clamps_and_finds_contradictions() {
        let (mut s, v, _) = rigid_system(&[0, 1]);
        let mut value = 3.0;
        assert!(!s.compute_value_from_inequalities(v, true, &mut value));
        let args = crate::compute::ComputeArgs {
            normal_pass: false,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert!(!s.compute_with_inequalities(v, &args));
        let k = s.globals.apply_state.slot();
        assert_eq!(s.g_nodes[v].t_status[k], crate::model::status::TStatus::Failed);
        let (mut s, v, _) = rigid_system(&[1, 2]);
        assert!(!s.compute_value_from_inequalities(v, true, &mut value));
        let (mut s, v, _) = rigid_system(&[1]);
        let mut value = 2.0;
        assert!(s.compute_value_from_inequalities(v, true, &mut value));
        assert_eq!(value, 3.5);
        let (mut s, v, _) = rigid_system(&[0]);
        let mut value = 3.0;
        assert!(s.compute_value_from_inequalities(v, true, &mut value));
        assert_eq!(value, 2.75);
    }

    /// `satisfied` (0x65b120) and `at_or_outside_bounds` (0x65bce0) of the linear inequality 21 (v − 3.5 ≥ 0) with the
    /// linear resolution t = 1e-8: the value 3.0 is not satisfied and outside, 3.5 is satisfied and at the bound, and
    /// 4.0 is satisfied and inside.
    #[test]
    fn a_linear_inequality_is_satisfied_at_and_inside_its_bound() {
        let (mut s, v, nodes) = rigid_system(&[1]);
        let e = nodes[0];
        assert!(!s.linear_inequality_satisfied(e) && s.at_or_outside_bounds(e));
        s.public_variable_set_value(v, 3.5);
        assert!(s.linear_inequality_satisfied(e) && s.at_or_outside_bounds(e));
        s.public_variable_set_value(v, 4.0);
        assert!(s.linear_inequality_satisfied(e) && !s.at_or_outside_bounds(e));
    }
}
