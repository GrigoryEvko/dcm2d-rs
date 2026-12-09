//! The FOA data of a regenerating g node: `DCM2_foa_regenerating_g_node_data` (vtable 0xD90A60).
//!
//! A regenerating node (`DCM2_foa_processor::regenerating`, 0x537710) takes its freedoms from the nodes that it
//! depends on: the dependees of its bonds of the types 15 and 24, else its control points. Its generation has no row
//! (`collect_supports` is 0x519f20, which gives 0), thus the freedoms go back to their lists, and the data only holds
//! them for the constraints of other nodes.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::GNode;
use super::model::{DataKind, FIXED, FoaData, FoaProcessor, FreedomNode};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::list::nodes_of;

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
}
