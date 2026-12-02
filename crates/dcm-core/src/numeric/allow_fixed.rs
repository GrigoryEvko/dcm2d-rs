//! `DCM2_mr_util::allow_parameter_to_be_fixed` (0x71f750) and its callees: the permission to fix a help parameter
//! of a parametric row during the solve, which `post_iteration_check` (0xacf8f0) and `check_step` (0xad0180) read.
//!
//! The subdiagram byte +368 is clear in the port: only the t nodes, the first-order analysis, and the homotopy write
//! it (refer to [`System::special_parametric_row`]). Thus the paths that read the byte as 1 do not run.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::numeric::subdiagram::Subdiagram;
use crate::system::System;
use crate::system::equal_distance::{EqualLink, EqualSizeKind};
use crate::system::nodes::{Bond, DNode, FixedState, GNode, VNode};
use crate::system::p_node::{D_HAS_P_NODE, EFFECTIVELY_FIXED, PNode};

/// The bit 0x80 of the byte +296 of a d node, which `allow_parameter_to_be_fixed` (0x71f875) tests.
const D_BIT_7: u32 = 0x80;

impl<F: Application> System<F> {
    /// `DCM2_mr_util::allow_parameter_to_be_fixed(h, subdiagram)` (0x71f750) with the subdiagram byte +368 clear.
    /// O(b) in the bonds of the g node of `h`, plus O(h·n) in the hes nodes and the p nodes.
    ///
    /// 1. An end that is not an alias parametric (`an_alias_parametric` of the g node of `h`) gives `true`.
    /// 2. `DCM2_find_equal_d_node(h, subdiagram)` (0x40d080, [`Self::find_equal_d_node`]) gives E or null. With E,
    ///    its equal size (slot 77) gives `false` if `DCM2_equal_size::defining` (0x487770,
    ///    [`Self::equal_size_defining`]) is not null, or if its slot 373 is not the base function and gives `true`.
    ///    Only `DCM2_equal_para` has its own slot 373 (`any_between_fixed`, 0x47f9d0, [`Self::any_between_fixed`]).
    /// 3. `DCM2_d_node::parameter_in_equation` (0x40cb60) of the d node of `h` gives `false`
    ///    ([`Self::parameter_in_equation`]).
    /// 4. A d node with the bit 0x80 of +296 gives `false`.
    /// 5. The p node of the end ([`Self::g_parameter_node`]) that is fixed (+248 is 0) or effectively fixed (the bit 2
    ///    of +184) gives `false`.
    /// 6. With E: each hes node of the equal parameter of E (slot 275), from the head, whose d node gives a fixed or
    ///    effectively fixed p node of the end (`parameter_node`) gives `false`.
    /// 7. Else the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    #[must_use]
    pub fn allow_parameter_to_be_fixed(&self, s: &Subdiagram, h: Id<Bond>) -> bool {
        let g = self.bonds[h].g_node;
        if !self.an_alias_parametric(g) {
            return true;
        }
        let d = self.bonds[h].d_node;
        let size = self.find_equal_d_node(h, Some(s)).map(|e| {
            self.equal_size_of_d(e)
                .expect("an internal equal parameter value has its equal size")
        });
        if let Some(size) = size
            && (self.equal_size_defining(size).is_some()
                || (self.equal_size(size).kind == EqualSizeKind::Para && self.any_between_fixed(size)))
        {
            return false;
        }
        if self.parameter_in_equation(d) || self.d_nodes[d].flags & D_BIT_7 != 0 {
            return false;
        }
        let fixed = |p: Id<PNode>| {
            let node = &self.p_nodes.nodes[p];
            node.fixed == FixedState::FIXED || node.flags & EFFECTIVELY_FIXED != 0
        };
        if self.g_parameter_node(g, d).is_some_and(fixed) {
            return false;
        }
        size.is_none_or(|size| {
            !self
                .equal_size(size)
                .hes
                .iter()
                .any(|&x| self.g_parameter_node(g, x).is_some_and(fixed))
        })
    }

    /// `DCM2_equal_para::any_between_fixed()` (slot 373, 0x47f9d0) of the equal parameter `size`: `true` if the two
    /// geometries of the d node of a hes node (all hes nodes, from the head) are fixed (+140 is 0). O(h).
    #[must_use]
    pub fn any_between_fixed(&self, size: Id<GNode>) -> bool {
        self.equal_size(size).hes.iter().any(|&x| {
            self.d_ends(x)
                .iter()
                .all(|&e| self.g_nodes[e].fixed == FixedState::FIXED)
        })
    }

    /// `DCM2_find_equal_d_node(h, subdiagram)` (0x40d080): the first internal equal parameter value (a PARAMETER_VALUE
    /// d node with an equal parameter handler, +288) of a bond of the g node of `h` (the list +168, from the head)
    /// whose p node has the bond (+112) `h`. A bond whose pair is also passive does not count. With a subdiagram,
    /// the d node must also be in it (`DCM2_subdiagram::contains(v)`, 0xab0370). O(b) in the bonds, plus O(v) in the
    /// v records.
    ///
    /// # Panics
    ///
    /// For a PARAMETER_VALUE with a handler that is not an equal parameter handler (the original has a `BUG`).
    #[must_use]
    pub fn find_equal_d_node(&self, h: Id<Bond>, s: Option<&Subdiagram>) -> Option<Id<DNode>> {
        let g = self.bonds[h].g_node;
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .find_map(|k| {
                let pair = self.bonds[k].pair.expect("a bond of a d node has a pair");
                if self.bonds[k].passive && self.bonds[pair].passive {
                    return None;
                }
                let d = self.bonds[k].d_node;
                let node = &self.d_nodes[d];
                if node.kind != ConstraintKind::PARAMETER_VALUE || node.equal.is_none() {
                    return None;
                }
                let Some(EqualLink::Parameter { p_node, .. }) = node.equal else {
                    panic!("slot 8 of the handler of a PARAMETER_VALUE in DCM2_find_equal_d_node (0x40d080) is null");
                };
                let found = self.p_nodes.nodes[p_node].bond == h && s.is_none_or(|s| subdiagram_contains(s, self, d));
                found.then_some(d)
            })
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
    ///    on its first geometry gives `equal_para_pnode`. Then a `DCM2_var_para_d_node` (slot 78 is `true`) on its
    ///    first geometry gives slot 182 (`var_para_pnode`). A PARAMETER_VALUE gives `None` if `g` is not its first
    ///    geometry.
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
            // Slot 78 (`var_para_d_node`, 0xb7fe40) of a `DCM2_var_para_d_node` gives `true`: slot 182.
            if let Some(p) = self.var_para_pnode(d) {
                return Some(p);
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

/// `DCM2_subdiagram::contains(v)` (0xab0370) of the d node `d`: `true` if a v record of `s` is `d`, or if the d node
/// of a v record is an internal d node of an equal derivative whose slot 81 (`my_equal_derivative_d_node`) is `d`.
/// O(v) in the v records.
pub(super) fn subdiagram_contains<F: Application>(s: &Subdiagram, system: &System<F>, d: Id<DNode>) -> bool {
    s.v.iter().any(|v| match v.node {
        VNode::D(x) if x == d => true,
        VNode::D(x) => matches!(system.d_nodes[x].equal, Some(EqualLink::Derivative { origin, .. }) if origin == d),
        _ => false,
    })
}
