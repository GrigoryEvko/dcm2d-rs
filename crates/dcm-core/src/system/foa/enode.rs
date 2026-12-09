//! The constraint data of an e node: `DCM2_foa_e_node_data` (vtable 0xDD1D10, 0x68 bytes, one row).
//!
//! The row of the data is the derivative of the equation with respect to each of its terms (`derivative_value`, slot
//! 30 of the cf node): the value of a variable, or a component of a geometry. A term of a fixed coefficient that is
//! exactly 0.0 (`rigid_zero_coefficient`) in a linear expression has no part in the row.

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::super::System;
use super::super::e_node::{ENode, Term};
use super::linear::add_at;
use super::model::{CData, CDataKind, CNode, FIXED, FoaData, FoaProcessor, FreedomNode};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::list::{Links, NodeList, move_to_list};

impl<F: Application> System<F> {
    /// `DCM2_e_node::allocate_foa_data(data, bond)` (0x53e560): a `DCM2_foa_e_node_data` of `e` at the head of the
    /// constraint list of `data` (the constructor 0x50c870: one row), and the pointer +192 of the e node. Its
    /// `initialise` (0x501ef0) is empty. O(1).
    pub(super) fn foa_allocate_e_data(pr: &mut FoaProcessor, e: Id<ENode>, data: Id<FoaData>) {
        let list = pr.data[data].constraints.expect("the data has its constraint list");
        let c = pr.c_data.insert(CData {
            links: Links::default(),
            kind: CDataKind::ENode,
            v: CNode::E(e),
            variable: false,
            variable_freedoms: None,
            rows: 1,
            apply: None,
            n_unfixed: 0,
            unfixed: [0, 0],
            auxiliary: [None, None],
            parameters: [0, 0],
        });
        move_to_list(&mut pr.c_data, &mut pr.c_lists, c, Some(list), None);
        pr.e_data.insert(e, c);
    }

    /// `DCM2_cf_node::rigid_zero_coefficient()` (0x2d5720) of the term `t`: a coefficient with no application pointer
    /// (+32, the fixed coefficient) whose value (+16) is exactly 0.0. O(1).
    fn foa_rigid_zero_coefficient(t: &Term) -> bool {
        t.fixed && t.value == 0.0
    }

    /// The terms of `e` that have a part in its row: each term of the stack (+240, from the top), but a rigid zero
    /// coefficient of a linear expression (slot 155). O(t).
    fn foa_e_terms(&self, e: Id<ENode>) -> Vec<Term> {
        let linear = self.e_linear_expression(e);
        self.e_nodes[e]
            .terms
            .iter()
            .filter(|t| !(linear && Self::foa_rigid_zero_coefficient(t)))
            .cloned()
            .collect()
    }

    /// The freedom of the term `t`: the freedom 0 of the data of a variable (slot 309), or the freedom at the index of
    /// the component (+80) of the data of the geometry of a g node term (`DCM2_foa_data::freedom_node`). O(1).
    ///
    /// # Panics
    ///
    /// For a variable with no FOA data: `DCM2_variable_g_node::generate_to_dimension` (0x534be0) has no port in the
    /// analysis. For a geometry with no FOA data: the original reads a null pointer.
    fn foa_term_freedom(&self, pr: &FoaProcessor, t: &Term) -> Id<FreedomNode> {
        let Some(&own) = pr.g_data.get(&t.variable) else {
            if t.component.is_none() {
                not_ported(
                    "DCM2_variable_g_node::generate_to_dimension of a variable term with no FOA data",
                    0x53_4be0,
                );
            }
            panic!("the geometry of a g node term of an e node has its FOA data (the original reads a null pointer)");
        };
        let index = t.component.unwrap_or(0);
        pr.data[own].current()[index]
    }

    /// `DCM2_foa_e_node_data::collect_supports(list, data, check)` (0x5064f0) of the record `c` of `e`: the freedom of
    /// each term ([`Self::foa_term_freedom`]) goes onto a stack, and `collect_excluded_unfixed` moves them into
    /// `list`. Without `check`, a system variable sets the byte +80 and gets its constraint freedom
    /// (`allocate_variable_freedom`). O(t·n).
    pub(super) fn foa_e_collect_supports(
        &self,
        pr: &mut FoaProcessor,
        c: Id<CData>,
        e: Id<ENode>,
        list: Id<NodeList<FreedomNode>>,
        (data, check): (Option<Id<FoaData>>, bool),
    ) {
        let stack: Vec<_> = self
            .foa_e_terms(e)
            .iter()
            .map(|t| self.foa_term_freedom(pr, t))
            .collect();
        Self::foa_collect_excluded_unfixed(pr, list, &stack, data);
        if !check && self.foa_system_variable(CNode::E(e)) {
            pr.c_data[c].variable = true;
            self.foa_allocate_variable_freedom(pr, c, list);
        }
    }

    /// `DCM2_gcf_node::angle_component()` (0x2d57a0) of the g node term `t`: the component 1 of a line, and the
    /// component 2 of the types 3 thru 6. O(1).
    fn foa_term_angle_component(&self, t: &Term) -> bool {
        let component = t.component.unwrap_or(usize::MAX);
        match self.geometry(t.variable).kind.0 {
            1 => component == 1,
            3..=6 => component == 2,
            _ => false,
        }
    }

    /// `DCM2_foa_e_node_data::write_derivatives(A1, data, A2, list, row)` (0x504ce0) of the record `c` of `e`. For
    /// each term with a part in the row, the derivative d (`derivative_value`, slot 30) times a scale goes into the
    /// row: added to A1 at the column (+112) of the freedom of the term, or subtracted from A2 if the freedom is in
    /// `list` (the local supports). A fixed freedom and a failed derivative give nothing. With the byte +80, the
    /// constraint freedom writes 1.0 into A2. O(t).
    ///
    /// The scale is 1/S (the first derivative scale) for the angle component of a geometry term, and for a variable
    /// term of an e node that is not an angle equation (slot 153), with the byte +552 of the variable clear
    /// ([`System::variable_resolution_byte`]). Else it is 1.0.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn foa_e_write_derivatives(
        &mut self,
        pr: &FoaProcessor,
        c: Id<CData>,
        e: Id<ENode>,
        a1: &mut Matrix,
        a2: &mut Matrix,
        row: i32,
    ) {
        let angle = self.e_angle_equation(e);
        let list = pr.named.local_supports;
        for t in self.foa_e_terms(e) {
            let f = self.foa_term_freedom(pr, &t);
            let scale = if t.component.is_none() {
                if angle || self.variable_resolution_byte(t.variable) {
                    1.0
                } else {
                    1.0 / pr.scales[0]
                }
            } else if self.foa_term_angle_component(&t) {
                1.0 / pr.scales[0]
            } else {
                1.0
            };
            let derivative = match t.component {
                None => self.cf_derivative_value(e, t.variable),
                Some(component) => self.gcf_derivative_value(e, t.variable, component),
            };
            let Some(d) = derivative else { continue };
            if pr.freedoms[f].status == FIXED {
                continue;
            }
            let value = d * scale;
            if pr.list_of(f) == Some(list) {
                add_at(a2, row, pr.freedoms[f].column, -value);
            } else {
                add_at(a1, row, pr.freedoms[f].column, value);
            }
        }
        if pr.c_data[c].variable {
            let f = pr.c_data[c]
                .variable_freedoms
                .as_ref()
                .and_then(|x| x.first().copied())
                .expect("a record with the byte +80 has its constraint freedom");
            super::linear::set_at(a2, row, pr.freedoms[f].column, 1.0);
        }
    }
}
