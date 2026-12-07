//! The entries of the equation and variable subsystem: variables (v nodes), p nodes, and equations (e nodes).
//!
//! The notes give the subsystem in section 47. An entry that the port does not support stops with a panic that names
//! the C function, its address, and the task that ports it.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use dcm_types::enums::NodeType;

use super::System;
use super::delete::e_handle;
use super::e_node::ENode;
use super::nodes::{DNode, GNode, RNode, VNode};
use super::p_node::PNode;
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

impl<F: Application> System<F> {
    /// Stop at `DCM_erase_g` (0x39a910) of a node whose erase path with equations has no port. A g node with no term of
    /// an e node continues, also in a system with variables and equations. O(t) in the terms of the e nodes, for each
    /// node of `g` and of its part children.
    ///
    /// The two stops:
    ///
    /// - A public variable: the manager erase (0x691ca0) then calls `DCM2_variable_g_node::erase` (0xb7f840), the path
    ///   of `DCM_erase_v`. The C interface has no such call, and the path is not measured.
    /// - A g node that is a term of an e node: `DCM2_g_node::erase` (0x5fb5b0) erases the cf list (+344) with
    ///   `DCM2_e_node::remove_reference` (0x458e00), and [`Self::isolated`] reads no e node (slot 159).
    ///
    /// # Panics
    ///
    /// For the two stops (task B.2, the erase of the equations).
    #[track_caller]
    pub(crate) fn stop_at_erase_of_a_term(&self, g: Id<GNode>) {
        if self.is_public_variable(g) {
            not_ported(
                "DCM_erase_g of a variable (DCM2_variable_g_node::erase, 0xb7f840)",
                0x39_a910,
                "B.2 (the erase of the variables)",
            );
        }
        let term = std::iter::once(g)
            .chain(self.g_nodes[g].part_children.iter().copied())
            .any(|node| {
                self.e_nodes
                    .iter()
                    .any(|(_, e)| e.terms.iter().any(|term| term.variable == node))
            });
        if term {
            not_ported(
                "DCM_erase_g of a g node term of an e node (DCM2_cf_node_list::erase, 0x2d5810, and \
                 DCM2_e_node::remove_reference, 0x458e00)",
                0x39_a910,
                "B.2 (the erase of the equations)",
            );
        }
    }

    /// Stop at the solve of `DCM_re_evaluate` (0x39ac10) for an inequality, which has no port. A linear equation and a
    /// non-linear equation continue: the paths of the solve that are not ported stop at their first use. O(e) in the
    /// e nodes.
    ///
    /// The resolve stage of the geometry of a g node term is a rank test in a local subdiagram: refer to
    /// `super::local_subdiagram`.
    ///
    /// An e node with a fixed constant (`DCM_add_e_value` and `DCM_add_e_pointer_value`, the bit 0 of the flag word
    /// +20 of the equation object) can also stop: `DCM2_e_node::implicitly_rigid_linear_equation` (0x459120) is true
    /// for such a linear equation with no term (and with terms whose cf nodes pass slot 36), thus `i_am_rigid`
    /// (0x45a820) gives the e node the rigid flag, and the port has no rigid e node. The records of the profile api
    /// show two cases. An e node with no term and a constant that is not near 0 gets the status `D_OVER_DEFINED` in the
    /// original and in the port (the seeds 456 and 1 thru 999). An e node with no term and the constant 0 gets
    /// `D_SOLVED` in the original, but `D_OVER_DEFINED` in the port (the seeds 80, 257, and 456). Thus the e nodes with
    /// a fixed constant and terms, and with a constant near 0, stop.
    ///
    /// # Panics
    ///
    /// If an e node is an inequality, or has a fixed constant and terms or a constant that is not more than
    /// 1000 times the linear resolution.
    #[track_caller]
    pub(crate) fn stop_at_equation_solve(&self) {
        let near_zero = 1000.0 * self.globals.resolutions.linear;
        for (_, e) in self.e_nodes.iter() {
            // The two inequality classes continue: the readers of their marks (`mark_inequality_dependents`) and of
            // their rows stop at their first use. An inequality object in a plain e node does not.
            if !matches!(
                e.equation.kind,
                super::e_node::EType::LINEAR | super::e_node::EType::NON_LINEAR
            ) && !e.class.inequality()
            {
                not_ported("the solve of an inequality", 0x45_b7d0, "B.2 (inequalities)");
            }
            let equation = &e.equation;
            let satisfied_or_terms = !e.terms.is_empty() || (equation.constant + equation.offset).abs() <= near_zero;
            // `implicitly_rigid_linear_equation` is false for a non-linear equation (the arc length equations have the
            // flag bit 0).
            let linear = equation.kind == super::e_node::EType::LINEAR;
            if linear && equation.flags & 1 != 0 && satisfied_or_terms {
                not_ported(
                    "the solve of an implicitly rigid e node with a fixed constant and terms or a residual near 0 \
                     (implicitly_rigid_linear_equation)",
                    0x45_9120,
                    "B.2 (rigid equations)",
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
    /// `DCM2_idimension_system::add_v(void *, DCM2_v_node *, bool *)` (0x62cb90). Refer to
    /// [`Self::add_radius_variable`].
    ///
    /// # Panics
    ///
    /// As [`Self::add_radius_variable`].
    pub fn add_vr(&mut self, av: AppPtr, r: Id<RNode>) -> Id<GNode> {
        self.add_radius_variable(av, r)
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

    /// `DCM_add_dv(ds, ad, g, v)` (0x39a7b0): a d node between the geometry `g` and the variable `v`. The C++ method
    /// (0x39f5f0) calls the manager `add_d(ad, g, v, false)` (0x68e830), the function of `DCM_add_d`: refer to
    /// [`Self::add_d`]. A null `ad` or a pair that `DCM2_dm_allowed` refuses gives `None` after the merge and the
    /// callback `dimension_type`.
    ///
    /// The d node goes into the application d list of the variable (`add_application_d_node`, 0x5e7110), as for a g
    /// node. The d node field of the variable (+544), which slot 157 (`get_d`) also reads, stays null: only
    /// `DCM2_pgm_loop_d_node::make_variable_dimension` (0x82a840) writes it, with the back link +400 of a PGM loop d
    /// node.
    ///
    /// # Panics
    ///
    /// As [`Self::add_d`].
    pub fn add_dv(&mut self, ad: AppPtr, g: Id<GNode>, v: Id<GNode>) -> Option<Id<DNode>> {
        self.add_d(ad, g, v)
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
        self.erase_p_terms_of_e(e);
        self.app.erased_node(NodeType::ENode, e_handle(e), node.app());
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
        self.set_requires_partitioning(p);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// `DCM_erase_v(ds, v)` (0x39a940): `DCM2_idim_sys_manager::erase(DCM2_g_node *)` (0x691ca0) of a public
    /// variable. O(n) in the nodes of the partition.
    ///
    /// The manager: a variable has no part child. `set_requires_partitioning` of the partition, then `erase_node`
    /// (0x642420). A free variable with no term has no d node (slot 157), no r node (slot 158), no e node (slot 159),
    /// and no bond, thus it is isolated: it leaves the state check of the partition, and the balance becomes not
    /// valid. Each other variable is not isolated, and the partition gets `reset(1, 0, 1, 0)`. Then slot 21
    /// ([`Self::erase_public_variable`]), the changed status 4, and the delete of the two checkers.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::erase_public_variable`].
    pub fn erase_v(&mut self, v: Id<GNode>) {
        let data = self.public_variable(v);
        let isolated = data.dimension.is_none() && data.equations.is_empty();
        let p = self.partition_of(v);
        self.set_requires_partitioning(p);
        if isolated {
            let partition = &mut self.partitions[p];
            if let Some((_, nodes)) = &mut partition.state_check {
                nodes.retain(|&node| node != v);
            }
            partition.balance_valid = false;
        } else {
            self.reset_with(p, true, false, true, false);
        }
        self.erase_public_variable(v);
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// Slot 21 of a public variable: `DCM2_variable_g_node::erase` (0xb7f840). O(t) in the terms of the variable.
    ///
    /// The d node +544 (of a PGM loop d node) and the ic node (+536) are null in the port. With no cf node of a v node (+528),
    /// the function is `DCM2_g_node::erase` (0x5fb5b0, `erase_variable_g_node`): `erased_node(4, v, av)`,
    /// and each e node of the cf list (+344) loses the term of the variable (`DCM2_e_node::remove_reference`, 0x458e00,
    /// which keeps the order of the other terms). With the cf node of the v node V:
    ///
    /// 1. `make_external` of the dimension data of V (0x384830, `DimensionData::make_external`).
    /// 2. Slot 50 (`update_cache(true)`) of the actual d node (slot 3, then slot 65) or of the actual r node (slot 7,
    ///    then slot 67) of V: the refresh of the dimension data with its callbacks.
    /// 3. `DCM2_g_node::erase` of the variable. The cf node of V goes with the cf list: slot 57 of V
    ///    (`DCM2_v_node::remove_reference`, 0xb85500) writes null into V +128.
    /// 4. Slot 41 of V (`set_dimension_properties`).
    ///
    /// # Panics
    ///
    /// For a d node of the type 46 (`find_pnodes` and `unset_variable_help_parameter`, task B.2, part p), and for the
    /// panics of the cache refresh.
    pub fn erase_public_variable(&mut self, v: Id<GNode>) {
        match self.public_variable(v).dimension {
            None => self.erase_variable_g_node(v),
            Some(VNode::D(d)) => {
                assert!(
                    self.d_nodes[d].kind.0 != 46,
                    "find_pnodes of the type 46 in DCM2_variable_g_node::erase (0xb7f840) comes with task B.2 (part p)"
                );
                self.d_nodes[d].data.make_external();
                self.update_d_cache(d, true);
                self.dimension_variables.remove(&d);
                self.erase_variable_g_node(v);
                self.set_dimension_properties(d);
            }
            Some(VNode::R(r)) => {
                self.r_nodes[r].data.make_external();
                self.update_r_cache(r, true);
                self.r_nodes[r].variable = None;
                self.erase_variable_g_node(v);
                self.set_r_dimension_properties(r);
            }
        }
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
    /// - In an apply state that is not 0, the read uses the present state. A residual callback of COMSOL reads the
    ///   values of the solve in this way. Before the first solve, the state is 1 (the partition constructor calls
    ///   `set_apply_transforms(1)`), and the transforms of the scalar freedom are 0, thus the read gives the start
    ///   value (+56).
    /// - In the state 0 (after the output), the manager globals byte +254 is set and +32 is clear (measured), thus the
    ///   read uses the state 0: the start value. The output wrote the value of the last state into the start value
    ///   (`DCM2_variable_g_node::apply_transform`, 0xb7e040).
    ///
    /// # Panics
    ///
    /// If `v` is not a public variable.
    #[must_use]
    pub fn variable_value(&self, v: Id<GNode>) -> f64 {
        // `enquire_value` switches to the g2 globals of the scalar freedom of the variable (the freedom +8), which are
        // the g2 globals of its partition, not the active ones. Measured with `gdb` in the ineq session 333: after a
        // `DCM_d_satisfied` of a different partition, the read uses the state 0 of the partition of the variable.
        let state = self.partition_g2(self.partition_of(v)).apply_state;
        self.public_variable(v).value_in(state)
    }

    /// `DCM_add_p_to_e(ds, ac, e, p)` (0x39a890): add the p node `p` to the equation `e`. O(n) in the partitions and
    /// the nodes, plus O(t) in the terms.
    ///
    /// The C function is a thunk of `dimension_system::add_p_to_e` (0x3a1010). That function first calls slot 13 of
    /// the manager with (0, 0): `DCM2_idim_sys_manager::reset(false, false)` (0x689710, [`Self::reset_manager`]).
    /// Thus each partition with an evaluation gets `clean_up_nodes`, and its nodes go back to the unknown list. Then
    /// `DCM2_idim_sys_manager::add_v_to_e(void *, e, p)` (0x68fec0) and `DCM2_idimension_system::add_p_to_e`
    /// (0x62d260), refer to [`Self::add_p_term`]. The manager gives 0 for a null e node or a null p node, with no
    /// other step: the C function does this test after the reset ([`Self::reset_for_add_p_to_e`]).
    ///
    /// Measured with `gdb` in the api session of the seed 4889 (size 30): at `DCM_add_p_to_e` (step 1075),
    /// `DCM2_idim_sys_manager::reset` calls `clean_up_nodes` of the partition of the last evaluation. Its unknown list
    /// gives the sequence of the reads of the next `DCM_re_evaluate`.
    ///
    /// # Panics
    ///
    /// If `e` or `p` is stale.
    pub fn add_p_to_e(&mut self, ac: AppPtr, e: Id<ENode>, p: Id<PNode>) -> i32 {
        self.reset_for_add_p_to_e();
        self.add_p_term(ac, e, p)
    }

    /// The reset of `dimension_system::add_p_to_e` (0x3a1010) before the manager: `DCM2_idim_sys_manager::reset(false,
    /// false)` (slot 13, 0x689710). The C function of a null e node or a null p node calls only this. O(n) in the
    /// partitions and the nodes.
    pub fn reset_for_add_p_to_e(&mut self) {
        self.reset_manager(false, false);
    }

    /// `DCM_erase_p(ds, p)` (0x39a960): the erase of the p node `p`, `DCM2_idim_sys_manager::erase(DCM2_p_node *)`
    /// (0x6921e0). The manager returns with no other step for a null p node: the C function does this test. Refer to
    /// [`Self::erase_application_p_node`]. O(b) in the bonds of the g node of `p`.
    ///
    /// # Panics
    ///
    /// As [`Self::erase_application_p_node`].
    pub fn erase_p(&mut self, p: Id<PNode>) {
        self.erase_application_p_node(p);
    }

    /// `DCM_status_p(ds, p)` (0x39aa70): the status +256 of the p node `p` (0x692990, then 0x854d10). The manager reads
    /// the p node with no null test. Refer to [`Self::p_node_status`]. O(1).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn status_p(&self, p: Id<PNode>) -> i32 {
        self.p_node_status(p)
    }

    /// `DCM_fix_p(ds, p)` (0x39ab70): `DCM2_idim_sys_manager::fix(DCM2_p_node *)` (0x692f80), then
    /// `DCM2_idimension_system::fix(DCM2_p_node *)` (0x854840). The manager returns with no other step for a null p
    /// node: the C function does this test. Refer to [`Self::fix_p_node`]. O(1).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    pub fn fix_p(&mut self, p: Id<PNode>) {
        self.fix_p_node(p);
    }

    /// `DCM_add_dp(ds, ad, p1, p2)` (0x39a7e0): the d node `DCM_EQUAL_PARAMETER` (17) between two p nodes,
    /// `dimension_system::add_d(void *, p_node *, p_node *)` (0x39fc50). `None` is a null p node. Refer to
    /// [`Self::equal_parameter_d_node`]. O(1).
    ///
    /// # Panics
    ///
    /// For two p nodes: task B.2 (the p nodes on curves).
    pub fn add_dp(&mut self, ad: AppPtr, p1: Option<Id<PNode>>, p2: Option<Id<PNode>>) -> Option<Id<DNode>> {
        self.equal_parameter_d_node(ad, p1, p2)
    }

    /// `DCM_parameter_node(ds, ap, g, d)` (0x39ab40): the p node of the dimension `d` on the geometry `g`,
    /// `DCM2_idim_sys_manager::parameter_node` (0x692d20), then `DCM2_idimension_system::parameter_node` (0x8577a0).
    /// Refer to [`Self::p_node_on_geometry`]. The manager slot 30 (`new_p_node`) is the base function, which does
    /// nothing. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::p_node_on_geometry`]. Also with the manager globals byte +16: then `dimension_system::parameter_node`
    /// (0x3a5ba0) calls `DCM2_idim_sys_manager::t_parameter_node` (0xaf7f50), which makes a t node (refer to
    /// [`super::t_nodes`]).
    pub fn parameter_node(&mut self, ap: AppPtr, g: Id<GNode>, d: Id<DNode>) -> Option<Id<PNode>> {
        if self.create_t_nodes() {
            super::t_nodes::t_node_stop("DCM2_idim_sys_manager::t_parameter_node", 0xaf_7f50);
        }
        self.p_node_on_geometry(ap, g, d)
    }

    /// `DCM_parameter_node_at_end(ds, ap, d, end)` (0x39ab50): the p node of the end `end` of the dimension `d`,
    /// `DCM2_idim_sys_manager::parameter_node` (0x692de0), then `DCM2_idimension_system::parameter_node` (0x857c60).
    /// Refer to [`Self::p_node_at_end`]. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::p_node_at_end`]. Also with the manager globals byte +16: then `dimension_system::parameter_node`
    /// (0x3a5db0) calls `DCM2_idim_sys_manager::t_parameter_node` (0xaf8030), which makes a t node (refer to
    /// [`super::t_nodes`]).
    pub fn parameter_node_at_end(&mut self, ap: AppPtr, d: Id<DNode>, end: i32) -> Option<Id<PNode>> {
        if self.create_t_nodes() {
            super::t_nodes::t_node_stop("DCM2_idim_sys_manager::t_parameter_node", 0xaf_8030);
        }
        self.p_node_at_end(ap, d, end)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// Return a system with the ellipse 1, the point 2 on it (the coincident 10 with the help parameter 0.2), and the
    /// p node 20 of the coincident on the ellipse.
    fn system_and_p_node() -> (System<TestApp>, Id<PNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d).expect("a p node");
        let _ = s.app.take_log();
        (s, p)
    }

    /// The erase of the variable of a RADIUS: the r node gets its application value again (the refresh of slot 50,
    /// with no rigidity read while the variable is there), then `erased_node(4)`, and the r node can be rigid again.
    #[test]
    fn the_erase_of_a_radius_variable_refreshes_the_r_node() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.5));
        app.dimensions.insert(2, (DType::Radius, 1.75));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("the circle");
        let r = s.add_r(AppPtr::from_addr(2), c).expect("the radius");
        let v = s.add_vr(AppPtr::from_addr(3), r);
        let _ = s.app.take_log();
        s.erase_v(v);
        assert_eq!(s.app.take_log(), ["dimension_value(2)", "erased_node(4, 3)"]);
        assert_eq!(s.r_nodes[r].variable, None);
        assert_eq!(s.r_nodes[r].data.internal_source, None);
        assert_eq!(s.r_nodes[r].data.value(), 1.75);
        assert_ne!(
            s.r_nodes[r].data.flags & crate::model::dimension::flags::READ_RIGIDITY,
            0
        );
        assert!(!s.g_nodes.contains(v));
    }

    #[test]
    fn status_fix_and_erase_of_a_p_node() {
        let (mut s, p) = system_and_p_node();
        assert_eq!(s.status_p(p), 0);
        s.fix_p(p);
        assert_eq!(s.status_p(p), 1);
        let _ = s.app.take_log();
        s.erase_p(p);
        assert_eq!(s.app.take_log(), vec!["erased_node(5, 20)".to_owned()]);
    }

    #[test]
    fn the_parametric_of_a_p_node_stays_when_its_bond_moves_onto_a_different_g_node() {
        let (mut s, p) = system_and_p_node();
        let ellipse = s.parametric(p);
        let h = s.p_nodes.nodes[p].bond;
        let other = s.bonds[s.bonds[h].pair.expect("a pair")].g_node;
        s.bonds[h].g_node = other;
        assert_eq!(s.parametric(p), ellipse);
    }

    #[test]
    fn add_p_to_e_adds_a_term_and_the_erase_of_the_equation_removes_it() {
        let (mut s, p) = system_and_p_node();
        s.app.equations.insert(7, (1, 0.0));
        let e = s.add_e(AppPtr::from_addr(7)).expect("a non-linear equation");
        assert_eq!(s.add_p_to_e(AppPtr::from_addr(8), e, p), 1);
        s.erase_e(e);
        assert!(s.p_nodes.nodes[p].terms.is_empty());
    }
}
