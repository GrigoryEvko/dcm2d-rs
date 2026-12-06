//! The inequality e nodes in the solve (task C.1kz): the dependents of an inequality, its threshold, and the guards of
//! the readers that the port does not have yet.
//!
//! `DCM2_idimension_system::initialise_nodes` (0x640540) calls `DCM2_e_node_list::mark_inequality_dependents`
//! (0x72f430) at the end of the initialise. Slot 162 (`mark_dependents`) of a `DCM2_inequality_e_node` (0x65afb0) and of
//! a `DCM2_linear_inequality_e_node` (0x65b030) writes the threshold, sets the bit 0 of the flag word +228 of the e
//! node, and marks the v nodes of the variable (`DCM2_variable_g_node::propagate_depends_on_inequality`, 0xb7f250).
//! The base slot (`DCM2_e_node::mark_dependents`, 0x458200) does nothing.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::e_node::{EClass, ENode};
use crate::system::nodes::GNode;
use crate::system::variable_solve::Cf;
use crate::system::{Partition, System};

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
    ///
    /// # Panics
    ///
    /// For a linear inequality on an angle variable: `DCM2_e_node::angle_equation` (0x458c70) of the class comes with
    /// task B.2 (angle equations).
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
        node.threshold = threshold;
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
    /// the v node of the variable is an angle). O(1).
    ///
    /// # Panics
    ///
    /// For a `DCM2_linear_inequality_e_node` on an angle variable: its slot is `DCM2_e_node::angle_equation`
    /// (0x458c70), which asks the equation object (slot 7) and slot 41 of each cf node (task B.2, angle equations).
    #[must_use]
    pub fn inequality_angle_equation(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        let angle = node.terms.first().is_some_and(|term| {
            self.is_public_variable(term.variable) && self.public_variable(term.variable).kind == 1
        });
        assert!(
            !(angle && node.class == EClass::LinearInequality),
            "DCM2_e_node::angle_equation (0x458c70) of a linear inequality on an angle variable comes with task B.2 \
             (angle equations)"
        );
        angle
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
    /// The cf list (+344) must have the count 2 (+16): one cf node of an inequality e node, and one other cf node (the
    /// last of each kind in the walk from the head). Then by the owner of the other cf node:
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
        let cfs = self.active_cfs(v);
        if cfs.len() != 2 {
            return false;
        }
        let mut inequality = None;
        let mut other = None;
        for cf in cfs {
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

    /// `DCM2_resolving_util::any_inequalities()` (0x923b50): `true` if the v node (+56) of a bond of the util has the
    /// bit 0 of +228. O(b) in the bonds of the util.
    #[must_use]
    pub(crate) fn util_any_inequalities(&self, u: &crate::system::resolve::ResolvingUtil) -> bool {
        u.bonds
            .iter()
            .any(|&h| self.d_nodes[self.bonds[h].d_node].depends_on_inequality)
    }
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
}
