//! The FOA data of a regenerating g node: `DCM2_foa_regenerating_g_node_data` (vtable 0xD90A60).
//!
//! A regenerating node (`DCM2_foa_processor::regenerating`, 0x537710) takes its freedoms from the nodes that it
//! depends on: the dependees of its bonds of the types 15 and 24, else its control points. Its generation has no row
//! (`collect_supports` is 0x519f20, which gives 0), thus the freedoms go back to their lists, and the data only holds
//! them for the constraints of other nodes.

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_matrix::Matrix;

use super::super::System;
use super::super::nodes::{DNode, GNode};
use super::model::{CData, CNode, DataKind, FIXED, FoaData, FoaProcessor, FreedomKind, FreedomNode};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The set type bits of a geometry (+28).
const SET_BITS: u32 = 0x400_0380;

impl<F: Application> System<F> {
    /// The new data of the regenerating node `g` (0x5330f0 with `regenerating`): a `DCM2_foa_regenerating_g_node_data`
    /// at +408 and its generation. O(1) plus the generation.
    pub(super) fn foa_regenerating_generate(&mut self, g: Id<GNode>, pr: &mut FoaProcessor) {
        let data = self.foa_new_data(pr, g, DataKind::Regenerating);
        self.foa_data_generate(pr, data);
    }

    /// The freedoms of the data `own` that are not auxiliary (the first `n_dof − n_auxiliary`, +128) and not fixed go
    /// onto `stack` once each. O(n).
    fn foa_push_free_freedoms(
        pr: &FoaProcessor,
        own: Id<FoaData>,
        flagged: &mut HashSet<Id<FreedomNode>>,
        stack: &mut Vec<Id<FreedomNode>>,
    ) {
        let current = pr.data[own].current();
        let count = current
            .len()
            .saturating_sub(usize::try_from(pr.data[own].n_auxiliary).unwrap_or(0));
        for &f in &current[..count] {
            if pr.freedoms[f].status != FIXED && flagged.insert(f) {
                stack.push(f);
            }
        }
    }

    /// `DCM2_foa_regenerating_g_node_data::initialise()` (0x527390) of the data `data` of the g node G. The result is
    /// `true`. O(b·n) in the bonds and the freedoms.
    ///
    /// 1. Each bond of G (the list +168 from the head) whose d node has the type 15 or 24: if the g node of its pair
    ///    bond (+64) is the dependee of the d node (`DCM2_d_node::dependee`), the freedoms of the data of that node.
    ///    A node with no data gives the data of its first split child (`DCM2_g_node::child(0)`) if the bond is passive
    ///    (+52 is 1), unless the d node is passive and the node is a rho variable.
    /// 2. With no bond of the types 15 and 24: the freedoms of the data of the control points of G
    ///    (`DCM2_g_node::stack_control_points`).
    /// 3. The freedoms of the data are the stack from its top.
    ///
    /// # Panics
    ///
    /// For the step 2, and for a passive d node to a node with an interpolation variable (slot 140): these have no
    /// port in the analysis.
    pub(super) fn foa_regenerating_initialise(&self, pr: &mut FoaProcessor, data: Id<FoaData>) -> bool {
        let g = pr.data[data].g;
        let mut flagged = HashSet::new();
        let mut stack = Vec::new();
        let mut found = false;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            found = true;
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if self.d_dependee(d) != Some(other) {
                continue;
            }
            let own = match pr.g_data.get(&other) {
                Some(&own) => own,
                None => {
                    let [h1, h2] = self.d_nodes[d].bonds;
                    if self.bonds[h1].passive && self.bonds[h2].passive {
                        if self.g_nodes[other].rho_variable.is_some() {
                            continue;
                        }
                        not_ported(
                            "slot 140 (interp_var_g) of a passive regenerating d node in the FOA",
                            0x52_7390,
                        );
                    }
                    if !self.bonds[h].passive {
                        continue;
                    }
                    let child = self
                        .split_nodes
                        .children
                        .get(&other)
                        .and_then(|children| children.first().copied());
                    let Some(own) = child.and_then(|c| pr.g_data.get(&c).copied()) else {
                        continue;
                    };
                    own
                }
            };
            Self::foa_push_free_freedoms(pr, own, &mut flagged, &mut stack);
        }
        if !found {
            not_ported(
                "stack_control_points of DCM2_foa_regenerating_g_node_data::initialise",
                0x52_7390,
            );
        }
        stack.reverse();
        pr.data[data].freedoms = stack;
        true
    }

    /// `DCM2_foa_d_node_data::write_regenerating_derivatives(A1, data, A2, list, row)` (0x50ada0) of the record `c`:
    /// for each end of the d node (the first bond, then its pair) that is regenerating, `write_derivatives_wrt` with
    /// the offset base of the end ([`Self::foa_write_derivatives_wrt`]). O(n·m) plus the regenerations.
    pub(super) fn foa_write_regenerating_derivatives(
        &mut self,
        pr: &FoaProcessor,
        c: Id<CData>,
        data: Id<FoaData>,
        a1: &mut Matrix,
        a2: &mut Matrix,
        row: i32,
    ) {
        let CNode::D(d) = pr.c_data[c].v else {
            not_ported(
                "write_regenerating_derivatives of a constraint data that is not a d node",
                0x50_ada0,
            );
        };
        for g in self.d_ends(d) {
            if self.foa_regenerating(g) {
                let base = self.offset_base(g);
                self.foa_write_derivatives_wrt(pr, (c, d), base, data, (a1, a2), row);
            }
        }
    }

    /// `DCM2_foa_c_data::write_derivatives_wrt(g, A1, data, A2, list, row)` (0x5095f0) of the record `c` of `d`: with
    /// freedoms of the data of `g` (slot 22 of a regenerating data, its freedoms) and a regeneration of `g` that
    /// succeeds (`regenerate_during_compute(false, false)`), each freedom of that data that is not auxiliary (slot
    /// 36) and is a freedom of `data` or a local support gets its column of derivatives
    /// ([`Self::foa_regenerating_derivatives`]): added to A1 from the row `row`, or subtracted from A2 for a local
    /// support. O(n·m) plus the regenerations.
    ///
    /// # Panics
    ///
    /// If `g` has no FOA data (the original reads a null pointer).
    fn foa_write_derivatives_wrt(
        &mut self,
        pr: &FoaProcessor,
        (c, d): (Id<CData>, Id<DNode>),
        g: Id<GNode>,
        data: Id<FoaData>,
        (a1, a2): (&mut Matrix, &mut Matrix),
        row: i32,
    ) {
        let own = *pr
            .g_data
            .get(&g)
            .expect("write_derivatives_wrt reads the FOA data of the regenerating node");
        if pr.data[own].n_freedoms() == 0 || !self.regenerate_during_compute(g, false, false) {
            return;
        }
        let list = pr.named.local_supports;
        for f in pr.data[own].current().to_vec() {
            if matches!(pr.freedoms[f].kind, FreedomKind::Auxiliary { .. }) {
                continue;
            }
            let support = pr.list_of(f) == Some(list);
            if !pr.data[data].has(f) && !support {
                continue;
            }
            let derivatives = self.foa_regenerating_derivatives(pr, (c, d), g, f);
            let column = pr.freedoms[f].column;
            for (i, value) in (0_i32..).zip(derivatives) {
                if support {
                    super::linear::add_at(a2, row + i, column, -value);
                } else {
                    super::linear::add_at(a1, row + i, column, value);
                }
            }
        }
    }

    /// `DCM2_foa_freedom_node::angular()` (0x537e10): a freedom of a g node (+72) whose component (+80) is the angle:
    /// 1 for a line, 2 for the types 3 thru 10, 17, and 26. O(1).
    fn foa_freedom_angular(&self, pr: &FoaProcessor, f: Id<FreedomNode>) -> bool {
        let FreedomKind::Plain(g) = pr.freedoms[f].kind else {
            return false;
        };
        let component = pr.freedoms[f].component;
        match self.geometry(g).kind.0 {
            1 => component == 1,
            3..=10 | 17 | 26 => component == 2,
            _ => false,
        }
    }

    /// `DCM2_foa_c_data::regenerating_derivatives(g, f, out)` (0x509130) of the record `c` of `d`: the finite
    /// differences of the residuals (slot 50, [`Self::foa_d_residual`]) of the rows (+96) when the component of the
    /// freedom `f` moves and the regenerating node `g` regenerates. O(m) plus the regenerations.
    ///
    /// 1. h = 10·A, times the size S of the processor for a freedom that is not angular. R0 are the residuals.
    /// 2. The g node G of `f` gets `canonical_modify(increments, k)` with h at the component of `f`, and the numeric
    ///    geometry of the constructor with the scales of the processor (the FOA centre of a set, else none).
    /// 3. If the offset base of `g` regenerates (`regenerate_during_compute(false, false)`): R+, then −h and a new
    ///    regeneration, and the result (R+ − R0)/h.
    /// 4. Else −2h: if the regeneration then fails, h and a regeneration, and the result 0. Else R−, and the result
    ///    (R0 − R−)/h. The geometry stays at −h.
    fn foa_regenerating_derivatives(
        &mut self,
        pr: &FoaProcessor,
        (c, d): (Id<CData>, Id<DNode>),
        g: Id<GNode>,
        f: Id<FreedomNode>,
    ) -> Vec<f64> {
        let base = self.offset_base(g);
        let r = self.globals.resolutions;
        let mut h = 10.0 * r.angular;
        if !self.foa_freedom_angular(pr, f) {
            h *= pr.size;
        }
        let FreedomKind::Plain(node) = pr.freedoms[f].kind else {
            not_ported(
                "regenerating_derivatives of a freedom that is not a freedom of a g node",
                0x50_9130,
            );
        };
        let component = usize::try_from(pr.freedoms[f].component).expect("a freedom of a g node has its component");
        let rows = usize::try_from(pr.c_data[c].rows).unwrap_or(0);
        let residuals = |s: &Self| -> Vec<f64> {
            (0..rows)
                .map(|i| s.foa_d_residual(pr, c, d, i32::try_from(i).unwrap_or(i32::MAX)))
                .collect()
        };
        let r0 = residuals(self);
        if self.is_variable_g(node) {
            not_ported(
                "regenerating_derivatives of the freedom of a variable g node (the numeric geometry of slot 310)",
                0x50_9130,
            );
        }
        let mut record = crate::numeric::subdiagram::NumericG::new(node);
        // The constructor of the numeric geometry (0x74dca0): the FOA centre (slot 372) of slot 228 for a set.
        let centre = (self.geometry(node).type_bit & SET_BITS != 0).then(|| self.foa_set_centre(node));
        let value = self.node_present_value(node);
        record.reference = self.foa_reference(node, centre, &value);
        record.angle_scale = pr.scales[0];
        let mut increments = [0.0; 6];
        let mut modify = |s: &mut Self, step: f64| {
            increments[component] = step;
            s.canonical_modify(&record, &increments);
        };
        modify(self, h);
        let mut out = vec![0.0; rows];
        if self.regenerate_during_compute(base, false, false) {
            let plus = residuals(self);
            modify(self, -h);
            let _ = self.regenerate_during_compute(base, false, false);
            for i in 0..rows {
                out[i] = (plus[i] - r0[i]) / h;
            }
        } else {
            modify(self, h * -2.0);
            if self.regenerate_during_compute(base, false, false) {
                let minus = residuals(self);
                for i in 0..rows {
                    out[i] = (r0[i] - minus[i]) / h;
                }
            } else {
                modify(self, h);
                let _ = self.regenerate_during_compute(base, false, false);
            }
        }
        out
    }
}
