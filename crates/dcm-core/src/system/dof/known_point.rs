//! The known case of a point: `DCM2_known_dof_point(g, data, info)` (0x41c0b0).
//!
//! A free point that is COINCIDENT to a fixed line, circle, or parametric curve moves along that curve. The function
//! gives that direction (or the centre of the circle) with no support search. The result `false` sends the point to
//! the support search of `DCM2_calc_single_geom_dof`.

use std::collections::BTreeSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::DofInfo;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

impl<F: Application> System<F> {
    /// `DCM2_known_dof_point(g, data, info)` (0x41c0b0). O(b) in the bonds of `g`, plus the validity of the
    /// partition at the first call.
    ///
    /// 1. A geometry that is not a point gives `false`.
    /// 2. The validity of the partition (slot 28, `idim_sys`) comes from the calculator cache
    ///    (`DCM2_cached_valid_idimsys`), or else from `any_overdefined(false)`, `any_compute_failures`, and
    ///    `any_jiggled_compute_failures`, which all must be `false`. The cache keeps it. An invalid partition gives
    ///    `false`.
    /// 3. A point that cannot move, or that has no jiggle ([`Self::find_trans_dir`]), gives `false`.
    /// 4. `store_bonds_for_dof` (0x5eb140) with `DCM2_valid_known_case_bond` (0x41c020) collects the bonds of the point
    ///    and of each split child (`DCM2_g_node::child`, from the index 0). No bond gives `false`.
    ///
    /// # Panics
    ///
    /// For a valid bond: the type classes of the far ends and the directions of the known case come with task T.4.
    pub(super) fn known_dof_point(&mut self, g: Id<GNode>, info: &mut DofInfo) -> bool {
        let _ = info;
        if self.geometry(g).kind != GeometryKind::POINT {
            return false;
        }
        let p = self.partition_of(g);
        let cached = self.partitions[p].dof_calculator.as_ref().and_then(|c| c.valid);
        let valid = cached.unwrap_or_else(|| {
            let valid =
                !(self.any_overdefined(p) || self.any_compute_failures(p) || self.any_jiggled_compute_failures(p));
            self.partitions[p].dof_calculator.get_or_insert_default().valid = Some(valid);
            valid
        });
        // The centre of `find_trans_dir` is (0, 0) (`v81`). Only a line reads it.
        if !valid || !self.geometry_can_move(g) || !self.find_trans_dir(g, Vec2::ZERO).found {
            return false;
        }
        let mut flagged = BTreeSet::new();
        let mut stack = Vec::new();
        self.store_bonds_for_dof(g, &mut flagged, &mut stack, None);
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            self.store_bonds_for_dof(child, &mut flagged, &mut stack, None);
        }
        assert!(
            stack.is_empty(),
            "the known case of DCM2_known_dof_point (0x41c0b0): a COINCIDENT to a fixed curve (the type classes of the \
             far ends, DCM2_geometry::equivalent, and the directions) comes with task T.4"
        );
        false
    }

    /// `DCM2_idimension_system::any_jiggled_compute_failures() const` (0x634b80): a g node of the resolved list (+72)
    /// with the t status 0 in the slot 2 (+224). O(n).
    #[must_use]
    pub fn any_jiggled_compute_failures(&self, p: Id<crate::system::Partition>) -> bool {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved)
            .into_iter()
            .any(|g| self.g_nodes[g].t_status[2] == crate::model::status::TStatus::Failed)
    }

    /// `DCM2_g_node::store_bonds_for_dof(flagged, stack, valid, from) const` (0x5eb140) of `n`: the bonds of the
    /// group of `n` that the identity bonds connect, with `valid`. O(b) in the bonds of the group.
    ///
    /// `from` is the identity d node of the call. With the flag, the function returns. Else it gets the flag. Then
    /// for each bond h of the list (+168) whose d node is not `from`: an identity bond (bit 0 of d +296) continues on
    /// the far end. Else, if the identity classes (+144) of the two ends are not one class more than 0, h goes on the
    /// stack if [`Self::valid_known_case_bond`] accepts it.
    fn store_bonds_for_dof(
        &self,
        n: Id<GNode>,
        flagged: &mut BTreeSet<Id<DNode>>,
        stack: &mut Vec<Id<Bond>>,
        from: Option<Id<DNode>>,
    ) {
        if let Some(d) = from
            && !flagged.insert(d)
        {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[n].bonds) {
            let d = self.bonds[h].d_node;
            if Some(d) == from {
                continue;
            }
            let [h1, h2] = self.d_nodes[d].bonds;
            let pair = if h == h1 { h2 } else { h1 };
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & 1 != 0 {
                self.store_bonds_for_dof(other, flagged, stack, Some(d));
                continue;
            }
            let class = self.g_nodes[n].identity_class;
            if (class <= 0 || class != self.g_nodes[other].identity_class) && self.valid_known_case_bond(h) {
                stack.push(h);
            }
        }
    }

    /// `DCM2_valid_known_case_bond(h)` (0x41c020): the original geometry node of the far end of `h`
    /// (`DCM2_h_node::original_geometry_node`, 0x61ded0: d +256 or +264) is a line, a circle, a type 12, or an alias
    /// parametric; the d node is a COINCIDENT (+236); the far end is not a system node (slot 55), has no bad output
    /// status, and cannot move. O(1).
    fn valid_known_case_bond(&self, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let [h1, _] = self.d_nodes[d].bonds;
        let ends = self.reference_ends(d);
        let far = if h == h1 { ends[1] } else { ends[0] };
        let kind = self.geometry(far).kind.0;
        (matches!(kind, 1 | 2 | 12) || self.an_alias_parametric(far))
            && self.d_nodes[d].kind == ConstraintKind::COINCIDENT
            && !self.system_node(far)
            && !matches!(self.g_nodes[far].status, 0 | 3..=9)
            && !self.geometry_can_move(far)
    }
}
