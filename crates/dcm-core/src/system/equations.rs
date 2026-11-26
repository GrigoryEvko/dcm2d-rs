//! The entries of the equation and variable subsystem: variables (v nodes), p nodes, and equations (e nodes).
//!
//! The notes give the subsystem in section 47. An entry that the port does not support stops with a panic that names
//! the C function, its address, and the task that ports it.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use dcm_types::enums::NodeType;

use super::System;
use super::delete::{e_handle, v_handle};
use super::e_node::ENode;
use super::nodes::{DNode, GNode, RNode};
use crate::model::arena::Id;
use crate::model::list::move_to_list;

/// The changed status 4 (not known) of a partition (+2776), which an erase writes.
const CHANGED_NOT_KNOWN: i32 = 4;

/// Stop at an entry of the equation subsystem that has no port.
#[cold]
#[track_caller]
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) of the equations and variables comes with task {task}")
}

/// The task of the p nodes: the parameter of the contact point of a dimension (notes section 47).
const P_NODES: &str = "B.2 (p nodes)";
/// The task of the variables and of the linear equations.
const EQUATIONS: &str = "B.2 (part a)";

impl<F: Application> System<F> {
    /// Stop at an entry whose path with variables and equations has no port. The entry `function` (with its
    /// address) continues only if the system has no e node and no public variable. O(n) in the g nodes.
    ///
    /// # Panics
    ///
    /// If the system has an e node or a public variable.
    #[track_caller]
    pub(crate) fn stop_at_equations(&self, function: &str, address: u32) {
        let equations = self.e_nodes.iter().next().is_some();
        let variables = self.g_nodes.iter().any(|(_, g)| g.public_variable.is_some());
        if equations || variables {
            not_ported(function, address, "B.2 (the solve of the variables and the equations)");
        }
    }

    /// Stop at the solve of `DCM_re_evaluate` (0x39ac10) for the paths of the equations that have no port: an
    /// inequality, and an equation with a g node term. A linear equation and a non-linear equation with variable terms
    /// continue: the paths of the non-linear solve that are not ported stop at their first use (for example the
    /// finite difference of `DCM2_cf_node::derivative_value`, 0x2d4eb0). O(e) in the e nodes.
    ///
    /// The resolve stage of the geometry of a g node term is a rank test in a local subdiagram (measured with `gdb` in
    /// `e2_equation_g_node`): `DCM2_g_node::mark_resolved`, `determine_resolve_level` (0x908a00),
    /// `DCM2_local_subdiagram::mark_resolved`, `matrix_rank`, `DCM2_nl_equation_row::write_derivative` (0x70a700), and
    /// the finite difference of the residual in `DCM2_cf_node::derivative_value` (two residual callbacks for each of
    /// the six derivatives).
    ///
    /// # Panics
    ///
    /// If an e node is an inequality, or if a term of an e node is not a public variable.
    #[track_caller]
    pub(crate) fn stop_at_equation_solve(&self) {
        for (_, e) in self.e_nodes.iter() {
            if !matches!(
                e.equation.kind,
                super::e_node::EType::LINEAR | super::e_node::EType::NON_LINEAR
            ) {
                not_ported("the solve of an inequality", 0x45_b7d0, "B.2 (inequalities)");
            }
            if e.terms.iter().any(|t| !self.is_public_variable(t.variable)) {
                not_ported(
                    "the rank test of a g node term in a local subdiagram (determine_resolve_level)",
                    0x90_8a00,
                    "N.3 (local subdiagrams) and B.2 (the finite difference of a non-linear term)",
                );
            }
        }
    }

    /// `DCM_add_v(ds, av)` (0x39a800): a free variable, `DCM2_idimension_system::add_v(void *)` (0x62cb10). Refer to
    /// [`Self::add_free_variable`].
    pub fn add_v(&mut self, av: AppPtr) -> Id<GNode> {
        self.add_free_variable(av)
    }

    /// `DCM_add_vd(ds, av, d)` (0x39a810): the variable of the dimension `d`,
    /// `DCM2_idimension_system::add_v(void *, DCM2_v_node *, bool *)` (0x62cb90). Refer to
    /// [`Self::add_dimension_variable`].
    ///
    /// # Panics
    ///
    /// If an end of `d` is not a point (task K.6c).
    pub fn add_vd(&mut self, av: AppPtr, d: Id<DNode>) -> Id<GNode> {
        self.add_dimension_variable(av, d)
    }

    /// `DCM_add_vr(ds, av, r)` (0x39a820): the variable of the dimension `r` on one geometry,
    /// `DCM2_idimension_system::add_v(void *, DCM2_v_node *, bool *)` (0x62cb90).
    ///
    /// # Panics
    ///
    /// Always: the port has no variables of an r node (task B.2).
    pub fn add_vr(&mut self, av: AppPtr, r: Id<RNode>) -> Id<GNode> {
        let _ = (av, r);
        not_ported("DCM_add_vr", 0x39_a820, EQUATIONS)
    }

    /// `DCM_add_e(ds, ae)` (0x39a830): an equation, `DCM2_idimension_system::add_e(void *, bool)` (0x62cc90). Refer to
    /// [`Self::add_equation`].
    ///
    /// # Panics
    ///
    /// For an inequality and a rigid linear equation (task B.2).
    pub fn add_e(&mut self, ae: AppPtr) -> Option<Id<ENode>> {
        self.add_equation(ae)
    }

    /// `DCM_add_v_to_e(ds, ac, e, v)` (0x39a860): add the variable `v` to the equation `e` with the coefficient
    /// pointer `ac`, `DCM2_idimension_system::add_g_to_e` (0x62cf30). Refer to [`Self::add_term`].
    ///
    /// # Panics
    ///
    /// As [`Self::add_term`].
    pub fn add_v_to_e(&mut self, ac: AppPtr, e: Id<ENode>, v: Id<GNode>) -> i32 {
        self.add_term(ac, e, v)
    }

    /// `DCM_add_g_to_e(ds, ac, e, g)` (0x39a880): add the geometry `g` to the equation `e`,
    /// `DCM2_idimension_system::add_g_to_e` (0x62cf30). The C function calls the same manager function as
    /// `DCM_add_v_to_e`. Refer to [`Self::add_term`].
    ///
    /// # Panics
    ///
    /// As [`Self::add_term`].
    pub fn add_g_to_e(&mut self, ac: AppPtr, e: Id<ENode>, g: Id<GNode>) -> i32 {
        self.add_term(ac, e, g)
    }

    /// `DCM_erase_e(ds, e)` (0x39a950): `DCM2_idim_sys_manager::erase(DCM2_e_node *)` (0x6920c0). O(n) in the nodes of
    /// the partition.
    ///
    /// The tests of the manager (slot 5 `allowed_to_erase`, which gives 1, and the globals byte +25, which is 0) let the
    /// erase occur. Slot 36 (`erasing`) is the base function, which does nothing. Then:
    ///
    /// 1. `DCM2_idimension_system::erase_node(e)` (0x6412e0): `check_recursion` is false (the port has no call into
    ///    the system during a callback), `reset(1)` of the partition, slot 21 of the e node (`DCM2_e_node::erase`,
    ///    0x45ba60), and the changed status 4. The erase stack of the manager (`erasing` and `clean_erase_stack`) has
    ///    no state in the port.
    /// 2. `set_requires_partitioning` of the partition, and the delete of the two checkers.
    ///
    /// `DCM2_e_node::erase`: slot 21 (`DCM2_cf_node::erase`) of each term of the stack, the newest first, and of each p
    /// node term (the port has none). Then `erased_node(3, e, ae)` for an e node of the e node list (+184), and the e
    /// node leaves its list. O(t) in the terms.
    pub fn erase_e(&mut self, e: Id<ENode>) {
        let p = self.partition_of_e(e);
        self.reset(p, true);
        move_to_list(&mut self.e_nodes, &mut self.e_lists, e, None, None);
        let node = self.e_nodes.remove(e).expect("a live e node");
        for term in &node.terms {
            if let Some(data) = self.g_nodes[term.variable].public_variable.as_mut() {
                data.equations.retain(|&other| other != e);
            }
        }
        self.app.erased_node(NodeType::ENode, e_handle(e), node.app());
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
        self.set_requires_partitioning(p);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// `DCM_erase_v(ds, v)` (0x39a940): `DCM2_idim_sys_manager::erase(DCM2_g_node *)` (0x691ca0) of a free variable
    /// with no term. O(n) in the nodes of the partition.
    ///
    /// The manager: a variable has no part child. `set_requires_partitioning` of the partition, then `erase_node`
    /// (0x642420): the variable has no d node, no r node, and no bond, thus it is isolated. It leaves the state check
    /// of the partition, and the balance becomes not valid. Then slot 21 (`DCM2_variable_g_node::erase`, 0xb7f840):
    /// with no cf node of a d node (+528) and no ic node (+536), `DCM2_g_node::erase` (0x5fb5b0), whose slot 43
    /// (`DCM2_variable_g_node::erased_node`, 0xb7c600) sends `erased_node(4, v, av)`. Then the changed status 4 and the
    /// delete of the two checkers.
    ///
    /// # Panics
    ///
    /// For a dimension variable (`make_external` of the dimension data and slot 41 of the d node) and for a variable
    /// with a term of an e node (the cf list +344): task B.2 (the erase of the variables).
    pub fn erase_v(&mut self, v: Id<GNode>) {
        let data = self.public_variable(v);
        assert!(
            data.dimension.is_none() && data.equations.is_empty(),
            "the erase of a dimension variable or of a variable with a term (DCM2_variable_g_node::erase, 0xb7f840) \
             comes with task B.2 (the erase of the variables)"
        );
        let p = self.partition_of(v);
        self.set_requires_partitioning(p);
        let partition = &mut self.partitions[p];
        if let Some((_, nodes)) = &mut partition.state_check {
            nodes.retain(|&node| node != v);
        }
        partition.balance_valid = false;
        let av = self.geometry(v).app;
        self.app.erased_node(NodeType::VNode, v_handle(v), av);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, v, None, None);
        let node = self.g_nodes.remove(v).expect("a live variable");
        self.bond_lists.remove(node.bonds);
        self.geometries
            .remove(node.geometry)
            .expect("the geometry of a variable");
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// `DCM_status_e(ds, e)` (0x39aa60): the status +216 of the e node (0x692840, then 0x6314b0). Refer to
    /// [`Self::equation_status`].
    #[must_use]
    pub fn status_e(&self, e: Id<ENode>) -> i32 {
        self.equation_status(e)
    }

    /// `DCM_status_v(ds, v)` (0x39aa50): the status +496 of the variable (0x692910, then 0x6314c0). Refer to
    /// [`Self::public_variable_status`].
    #[must_use]
    pub fn status_v(&self, v: Id<GNode>) -> i32 {
        self.public_variable_status(v)
    }

    /// `DCM_value(ds, v)` (0x39aae0): the value of a variable, `DCM2_idim_sys_manager::value` (0x692ae0),
    /// `DCM2_idimension_system::value` (0x632380), and `DCM2_variable_g_node::enquire_value` (0xb7dca0). O(1).
    ///
    /// `enquire_value` reads `DCM2_variable::value(var, 1)` (0xb7baa0) in the apply state of `DCM2_switch_to`
    /// (0x5a6b80, measured with `gdb`):
    ///
    /// - During a solve (the apply state is not 0), the read uses the present state. A residual callback of COMSOL reads
    ///   the values of the solve in this way.
    /// - In the state 0 (before a solve and after the output), the manager globals byte +254 is set and +32 is clear
    ///   (measured), thus the read uses the state 0: the start value (+56). The output wrote the value of the last
    ///   state into the start value (`DCM2_variable_g_node::apply_transform`, 0xb7e040).
    ///
    /// # Panics
    ///
    /// If `v` is not a public variable.
    #[must_use]
    pub fn variable_value(&self, v: Id<GNode>) -> f64 {
        self.public_variable(v).value_in(self.globals.apply_state)
    }

    /// `DCM_add_p_to_e(ds, ac, e, p)` (0x39a890): add a p node to the equation `e`,
    /// `DCM2_idimension_system::add_p_to_e` (0x62d260). The port has no p node, thus the entry takes no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn add_p_to_e(&mut self, ac: AppPtr, e: Id<ENode>) -> i32 {
        let _ = (ac, e);
        not_ported("DCM_add_p_to_e", 0x39_a890, P_NODES)
    }

    /// `DCM_erase_p(ds, p)` (0x39a960): the erase of a p node (0x6921e0). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn erase_p(&mut self) {
        not_ported("DCM_erase_p", 0x39_a960, P_NODES)
    }

    /// `DCM_status_p(ds, p)` (0x39aa70): the status +256 of a p node (0x692990, then 0x854d10). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn status_p(&mut self) -> i32 {
        not_ported("DCM_status_p", 0x39_aa70, P_NODES)
    }

    /// `DCM_fix_p(ds, p)` (0x39ab70): `DCM2_idimension_system::fix(DCM2_p_node *)` (0x854840). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn fix_p(&mut self) {
        not_ported("DCM_fix_p", 0x39_ab70, P_NODES)
    }

    /// `DCM_add_dp(ds, ad, p1, p2)` (0x39a7e0): a d node between two p nodes, `dimension_system::add_d(void *, p_node
    /// *, p_node *)` (0x39fc50). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn add_dp(&mut self, ad: AppPtr) -> Option<Id<DNode>> {
        let _ = ad;
        not_ported("DCM_add_dp", 0x39_a7e0, P_NODES)
    }

    /// `DCM_parameter_node(ds, ap, g, d)` (0x39ab40): the p node of the dimension `d` on the geometry `g`,
    /// `DCM2_idimension_system::parameter_node` (0x8577a0). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn parameter_node(&mut self, ap: AppPtr, g: Id<GNode>, d: Id<DNode>) -> ! {
        let _ = (ap, g, d);
        not_ported("DCM_parameter_node", 0x39_ab40, P_NODES)
    }

    /// `DCM_parameter_node_at_end(ds, ap, d, end)` (0x39ab50): the p node of an end of the dimension `d`,
    /// `DCM2_idimension_system::parameter_node` (0x857c60). The port has no p node.
    ///
    /// # Panics
    ///
    /// Always: the port has no p nodes (task B.2).
    pub fn parameter_node_at_end(&mut self, ap: AppPtr, d: Id<DNode>, end: i32) -> ! {
        let _ = (ap, d, end);
        not_ported("DCM_parameter_node_at_end", 0x39_ab50, P_NODES)
    }
}
