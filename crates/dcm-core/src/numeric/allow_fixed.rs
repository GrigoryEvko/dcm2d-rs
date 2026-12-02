//! `DCM2_mr_util::allow_parameter_to_be_fixed` (0x71f750) and its callees: the permission to fix a help parameter
//! of a parametric row during the solve, which `post_iteration_check` (0xacf8f0) and `check_step` (0xad0180) read.
//!
//! The subdiagram byte +368 is clear in the port: only the t nodes, the first-order analysis, and the homotopy write
//! it (refer to [`System::special_parametric_row`]). Thus the paths that read the byte as 1 do not run.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::p_node::{D_HAS_P_NODE, EFFECTIVELY_FIXED, PNode};

/// The bit 0x80 of the byte +296 of a d node, which `allow_parameter_to_be_fixed` (0x71f875) tests.
const D_BIT_7: u32 = 0x80;

impl<F: Application> System<F> {
    /// `DCM2_mr_util::allow_parameter_to_be_fixed(h, subdiagram)` (0x71f750) with the subdiagram byte +368 clear.
    /// O(b) in the bonds of the g node of `h`, plus O(n) in its p nodes.
    ///
    /// 1. An end that is not an alias parametric (`an_alias_parametric` of the g node of `h`) gives `true`.
    /// 2. `DCM2_find_equal_d_node(h, subdiagram)` (0x40d080) gives no d node ([`Self::find_equal_d_node`]). Thus the
    ///    equal size tests (slot 77 and `DCM2_equal_size::defining`) and the walk of the hes nodes do not run.
    /// 3. `DCM2_d_node::parameter_in_equation` (0x40cb60) of the d node of `h` gives `false`
    ///    ([`Self::parameter_in_equation`]).
    /// 4. A d node with the bit 0x80 of +296 gives `false`.
    /// 5. The p node of the end ([`Self::g_parameter_node`]) that is fixed (+248 is 0) or effectively fixed (the bit 2
    ///    of +184) gives `false`.
    /// 6. Else the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of the three callees.
    #[must_use]
    pub fn allow_parameter_to_be_fixed(&self, h: Id<Bond>) -> bool {
        let g = self.bonds[h].g_node;
        if !self.an_alias_parametric(g) {
            return true;
        }
        let d = self.bonds[h].d_node;
        self.find_equal_d_node(g);
        if self.parameter_in_equation(d) || self.d_nodes[d].flags & D_BIT_7 != 0 {
            return false;
        }
        !self.g_parameter_node(g, d).is_some_and(|p| {
            let node = &self.p_nodes.nodes[p];
            node.fixed == FixedState::FIXED || node.flags & EFFECTIVELY_FIXED != 0
        })
    }

    /// `DCM2_find_equal_d_node(h, subdiagram)` (0x40d080) for the g node `g` of `h`: the walk of the bonds of `g` (the
    /// list +168) gives null. O(b) in the bonds.
    ///
    /// The original looks only at a d node of the type 46 (PARAMETER_VALUE) with an equal handler (+288). The port
    /// makes an equal handler only for an internal distance, thus the result is null.
    ///
    /// # Panics
    ///
    /// For a PARAMETER_VALUE with an equal handler (slot 8 of the handler, task N.3).
    pub fn find_equal_d_node(&self, g: Id<GNode>) {
        for k in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[k].d_node;
            assert!(
                self.d_nodes[d].kind != ConstraintKind::PARAMETER_VALUE || self.d_nodes[d].equal.is_none(),
                "DCM2_find_equal_d_node (0x40d080) of a PARAMETER_VALUE with an equal handler comes with task N.3"
            );
        }
    }

    /// `DCM2_d_node::parameter_in_equation()` (0x40cb60). O(1) for the d nodes that give `false`.
    ///
    /// The result is `false` if no end has the alias 3, or if an end has no active cf node (`n_active_cf`). Each
    /// path of the original that reads the dimension data (slot 6 and `help_point_available`) gives `false` when
    /// one of the two counts is 0. Else the original flags the e nodes of the cf nodes of the first end and looks
    /// for a flagged e node of the second end.
    ///
    /// # Panics
    ///
    /// For two ends with active cf nodes and an end with the alias 3: the walk of the e nodes comes with task N.3.
    #[must_use]
    pub fn parameter_in_equation(&self, d: Id<DNode>) -> bool {
        let [g1, g2] = self.d_ends(d);
        if !self.an_alias_parametric(g1) && !self.an_alias_parametric(g2) {
            return false;
        }
        if self.n_active_cf(g1) == 0 || self.n_active_cf(g2) == 0 {
            return false;
        }
        panic!("the e node walk of DCM2_d_node::parameter_in_equation (0x40cb60) comes with task N.3")
    }

    /// `DCM2_g_node::parameter_node(d)` (0x854dc0) of the end `g` of the d node `d`: the p node of the parameter of
    /// `g` in `d`, or `None`. O(n) in the p nodes of the original of `g`.
    ///
    /// 1. For a d node that is not a PARAMETER_VALUE (46): the p node (+88) of the bond of `d` on `g` (the first
    ///    bond if `g` is the first geometry +256 or the g node of the first bond, else the second bond) if its g
    ///    node (`DCM2_p_node::parametric`) is `g`. Else, a d node without the bit 0x10 of +296 gives `None`.
    /// 2. An internal equal PARAMETER_VALUE (`an_internal_equal_parameter_value`, the type 46 with an equal handler)
    ///    on its first geometry gives `equal_para_pnode`. Slot 78 (`var_para_d_node`) of a d node of the port is
    ///    the base function, which gives `false`. A PARAMETER_VALUE gives `None` if `g` is not its first geometry.
    /// 3. The p node list (+184) of the original of `g` (slot 63), from its head: for a PARAMETER_VALUE the first p
    ///    node whose parameter bond (+120) is a bond of `d`, else the first p node whose bond (+112) is a bond of
    ///    `d`.
    ///
    /// # Panics
    ///
    /// For a PARAMETER_VALUE with a helper object (+288) that is not an equal parameter handler.
    #[must_use]
    pub fn g_parameter_node(&self, g: Id<GNode>, d: Id<DNode>) -> Option<Id<PNode>> {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        let first = self.bonds[h1].g_node;
        let value = node.kind == ConstraintKind::PARAMETER_VALUE;
        if !value {
            let h = if g == first { h1 } else { h2 };
            if let Some(&p) = self.p_nodes.by_bond.get(&h)
                && self.parametric(p) == g
            {
                return Some(p);
            }
            if node.flags & D_HAS_P_NODE == 0 {
                return None;
            }
        }
        if value && g == first {
            match node.equal {
                Some(EqualLink::Parameter { p_node, .. }) => return Some(p_node),
                Some(_) => panic!("an internal equal dimension of the type 46 has the handler of an equal parameter"),
                None => {}
            }
        }
        if value && g != first {
            return None;
        }
        let list = self.p_nodes.by_g.get(&self.split_original(g))?;
        nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, *list)
            .into_iter()
            .find(|&p| {
                let node = &self.p_nodes.nodes[p];
                let bond = if value { node.parameter_bond } else { Some(node.bond) };
                bond.is_some_and(|b| self.bonds[b].d_node == d)
            })
    }
}
