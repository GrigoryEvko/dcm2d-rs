//! The FOA data of a variable g node: `DCM2_variable_g_node::generate_foa_data` (0x534a80) and
//! `DCM2_foa_variable_g_node_data` (vtable 0xD91060).
//!
//! The data has one freedom: the value of the variable. With one active cf node in the cf list of the variable (+344),
//! the v node of that cf node gives the one constraint of the data, and its derivatives are the only rows.

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::super::System;
use super::super::nodes::{DNode, GNode};
use super::super::variable_solve::Cf;
use super::model::{CNode, DataKind, FoaData, FoaProcessor, FreedomKind};
use crate::model::arena::Id;
use crate::model::list::NodeList;

impl<F: Application> System<F> {
    /// The head of the cf list (+344) of the variable `g` if the count of the list (+16, the active cf nodes) is 1,
    /// else `None`. O(t log t) in the cf nodes.
    ///
    /// The cf list of a chain variable has the cf node of its d node, which counts if it is not passive. The cf list of
    /// a public variable is [`System::active_cfs`]. The rho variable of a conic has no cf node: measured with `gdb` in
    /// the api session of the seed 2210, the count of the `DCM2_rho_variable_g_node` is 0.
    fn foa_variable_cf(&self, g: Id<GNode>) -> Option<Cf> {
        let node = &self.g_nodes[g];
        if let Some(variable) = node.variable.as_deref() {
            return (!variable.cf_passive).then_some(Cf::Dimension(variable.d_node));
        }
        if node.public_variable.is_some() {
            let active = self.active_cfs(g);
            return match active[..] {
                [cf] => Some(cf),
                _ => None,
            };
        }
        None
    }

    /// `DCM2_d_node::replaced_by()` (0x4082c0) of `actual_d_node` (slot 65, the d node itself for each class of d
    /// node): the end of the chain of the replacements (+272). In the port, only the original of a directed distance
    /// has a replacement. O(k) in the chain.
    fn foa_replaced_by(&self, d: Id<DNode>) -> Id<DNode> {
        let mut last = d;
        while let Some(next) = self.directed_d_node_of(last) {
            last = next;
        }
        last
    }

    /// The v node of the cf node `cf` for slot 132 (`allocate_foa_data`) of a variable data: a d node (slot 3,
    /// `a_d_node`) goes to its replacement ([`Self::foa_replaced_by`]). O(1).
    fn foa_variable_v_node(&self, cf: Cf) -> CNode {
        match cf {
            Cf::Dimension(d) => CNode::D(self.foa_replaced_by(d)),
            Cf::Radius(r) => CNode::R(r),
            Cf::Equation(e) => CNode::E(e),
        }
    }

    /// `DCM2_variable_g_node::generate_foa_data(processor)` (0x534a80) of the variable `g`. O(1) plus the generation.
    ///
    /// 1. With one active cf node of a d node: the p node of the replacement of the d node (slot 182,
    ///    `var_para_pnode`) gets its data if the root number of its parametric is not −1 (the action 1 and the
    ///    generation, [`Self::foa_p_node_generate`]).
    /// 2. A `DCM2_foa_variable_g_node_data` at +408, and its generation (slot 26) if the node is dormant or its root
    ///    number (+128, `DCM2_roots::current`) is not −1.
    pub(super) fn foa_variable_generate(&mut self, g: Id<GNode>, pr: &mut FoaProcessor) {
        if let Some(Cf::Dimension(d)) = self.foa_variable_cf(g)
            && let Some(p) = self.var_para_pnode(self.foa_replaced_by(d))
        {
            self.foa_p_node_generate(pr, p);
        }
        let data = pr.data.insert(FoaData::new(DataKind::Variable, g));
        pr.g_data.insert(g, data);
        if self.is_dormant(g) || self.g_nodes[g].root_number != -1 {
            self.foa_data_generate(pr, data);
        }
    }

    /// `DCM2_foa_variable_g_node_data::initialise()` (0x51d140): the constraint list, then
    /// `DCM2_foa_g_data::initialise()` (0x51b8f0) with `n_dof` 1 (0x51a030): one freedom of the g node in the
    /// independent list, with the component and the kind 0. The result is `true`. O(1).
    pub(super) fn foa_variable_initialise(pr: &mut FoaProcessor, data: Id<FoaData>) -> bool {
        if pr.data[data].constraints.is_none() {
            pr.data[data].constraints = Some(pr.c_lists.insert(NodeList::new()));
        }
        let g = pr.data[data].g;
        let independent = pr.named.independent;
        let f = pr.new_freedom(FreedomKind::Plain(g), independent);
        pr.freedoms[f].component = 0;
        pr.freedoms[f].dof_kind = 0;
        pr.data[data].freedoms = vec![f];
        true
    }

    /// `DCM2_foa_variable_g_node_data::process_constraints()` (0x51c610): with one active cf node, slot 132
    /// (`allocate_foa_data(data, null)`) of its v node ([`Self::foa_variable_v_node`]), then
    /// `process_auxiliary_freedoms(null)` (slot 10). O(n).
    pub(super) fn foa_variable_process_constraints(&mut self, pr: &mut FoaProcessor, data: Id<FoaData>) {
        let Some(cf) = self.foa_variable_cf(pr.data[data].g) else {
            return;
        };
        match self.foa_variable_v_node(cf) {
            CNode::D(d) => self.foa_allocate_d_data(pr, d, data, None),
            CNode::R(r) => self.foa_allocate_r_data(pr, r, data),
            CNode::E(e) => Self::foa_allocate_e_data(pr, e, data),
        }
        self.foa_process_auxiliary_freedoms(pr, data, None);
    }

    /// `DCM2_foa_variable_g_node_data::populate_derivative_matrices(A1, A2)` (0x51c6f0): with one active cf node, slot
    /// 33 (`write_derivatives(A1, data, A2, local supports, 0)`) of the constraint data of its v node (+192). O(n).
    ///
    /// # Panics
    ///
    /// If the v node has no constraint data: the original reads a null pointer.
    pub(super) fn foa_variable_populate(
        &mut self,
        pr: &mut FoaProcessor,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
    ) {
        let Some(cf) = self.foa_variable_cf(pr.data[data].g) else {
            return;
        };
        match self.foa_variable_v_node(cf) {
            CNode::D(d) => {
                let c = *pr
                    .d_data
                    .get(&d)
                    .expect("the d node of a variable has its constraint data (+192)");
                self.foa_write_derivatives(pr, c, data, a1, a2, 0);
            }
            CNode::R(r) => {
                let c = *pr
                    .r_data
                    .get(&r)
                    .expect("the r node of a variable has its constraint data (+192)");
                self.foa_r_write_derivatives(pr, c, r, a1, a2, 0);
            }
            CNode::E(e) => {
                let c = *pr
                    .e_data
                    .get(&e)
                    .expect("the e node of a variable has its constraint data (+192)");
                self.foa_e_write_derivatives(pr, c, e, a1, a2, 0);
            }
        }
    }
}
