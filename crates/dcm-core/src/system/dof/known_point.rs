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
    /// 5. One bond for each type class of the far ends ([`Self::unique_type_class_bonds`]).
    /// 6. The far ends must agree ([`Self::far_ends_agree`]). Else the result is `false`.
    /// 7. The freedom of the point from the far ends ([`Self::known_direction`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::known_direction`], and of the type classes (incomplete types tables).
    pub(super) fn known_dof_point(&mut self, g: Id<GNode>, info: &mut DofInfo) -> bool {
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
        let stack = self.unique_type_class_bonds(&stack);
        if stack.is_empty() || !self.far_ends_agree(&stack) {
            return false;
        }
        self.known_direction(&stack, info)
    }

    /// The bonds of the stack of `DCM2_known_dof_point` (0x41c0b0) with a different type class of the far end, in the
    /// order of the stack (the decompiled lines 120 thru 205). `stack` and the result have the top last. O(n).
    ///
    /// The walk takes the bonds from the top. The far end is the original geometry node of the pair bond
    /// (`DCM2_h_node::original_geometry_node`, the reference end), and its class is slot 334 (`type_class`) with its
    /// component (`g_comp`). A bond with no class stays. A bond whose class has the flag of an earlier bond goes. The
    /// kept bonds go onto a second stack, and then back onto the first one: that keeps the order.
    fn unique_type_class_bonds(&self, stack: &[Id<Bond>]) -> Vec<Id<Bond>> {
        let mut flagged = BTreeSet::new();
        let mut kept: Vec<Id<Bond>> = stack
            .iter()
            .rev()
            .copied()
            .filter(|&h| {
                let far = self.far_reference(h);
                self.node_type_class(far).is_none_or(|class| flagged.insert(class))
            })
            .collect();
        kept.reverse();
        kept
    }

    /// The reference end of the far side of the bond `h` of a d node: d +264 for the first bond, else d +256. O(1).
    fn far_reference(&self, h: Id<Bond>) -> Id<GNode> {
        let d = self.bonds[h].d_node;
        let ends = self.reference_ends(d);
        if h == self.d_nodes[d].bonds[0] {
            ends[1]
        } else {
            ends[0]
        }
    }

    /// The split original (slot 62) of the far end of `h`: the g node of the list of the pair bond. O(1).
    fn far_original(&self, h: Id<Bond>) -> Id<GNode> {
        let d = self.bonds[h].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let pair = if h == h1 { h2 } else { h1 };
        self.split_original(self.bonds[pair].g_node)
    }

    /// The test of the far ends of `DCM2_known_dof_point` (0x41c0b0, the decompiled lines 211 thru 260 and 335 thru
    /// 345): the split originals (slot 62) of the far ends of the bonds, from the top, are one node, or each one has
    /// the geometry type of the first one and `DCM2_geometry::equivalent(first, g_comp(first), other, g_comp(first))`
    /// (0x5cab40) gives `true`. The far ends are lines, circles, the type 12, or alias parametrics, thus `g_comp` is
    /// the full component of the type, and `equivalent` is `DCM2_geometry::identical(first, other, L, A, false)` in
    /// the apply state of the calculator. O(n).
    fn far_ends_agree(&self, stack: &[Id<Bond>]) -> bool {
        let mut originals = stack.iter().rev().map(|&h| self.far_original(h));
        let Some(first) = originals.next() else {
            return true;
        };
        let kind = self.geometry(first).kind;
        let r = self.globals.resolutions;
        let view = self.bond_globals().view;
        let a = self.bond_geometry(first);
        originals.all(|other| {
            other == first
                || (self.geometry(other).kind == kind
                    && crate::system::failure::rig::identical(
                        &a,
                        &self.bond_geometry(other),
                        r.linear,
                        r.angular,
                        &view,
                    ))
        })
    }

    /// The last loop of `DCM2_known_dof_point` (0x41c0b0, the decompiled lines 261 thru 334): for each bond from the
    /// top, the split original of the far end gives the freedom of the point `g`. O(n).
    ///
    /// - A line: `set_trans_dir` with its direction (slot 172, `direction(true, true)`) in the normal state
    ///   (`DCM2_at_normal_dof`). The result is `true`.
    /// - A circle (the type 2): `set_trans_centre` with its position (slot 169) in the normal state. The result is
    ///   `true`.
    /// - Each other type: if the g node of the bond is a point, and the reference end of the far side
    ///   (`DCM2_h_node::original_geometry_node` of the pair bond) is a parametric curve
    ///   (`DCM2_geom_is_parametric_curve`), `DCM2_parameter_data` of the pair bond in the normal state
    ///   ([`Self::parameter_data`]) gives `set_trans_inst_dir` with its direction, and the result is `true`. Else the
    ///   walk continues.
    ///
    /// The result is `false` after the last bond.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::parameter_data`].
    fn known_direction(&self, stack: &[Id<Bond>], info: &mut DofInfo) -> bool {
        let normal = self.at_normal_dof();
        for &h in stack.iter().rev() {
            let original = self.far_original(h);
            let mut view = self.bond_globals().view;
            view.state = normal;
            match self.geometry(original).kind {
                GeometryKind::LINE => {
                    let direction = self.bond_geometry(original).direction(&view);
                    info.set_translation(2, direction);
                    return true;
                }
                GeometryKind::CIRCLE => {
                    let centre = self.bond_geometry(original).value(&view);
                    info.set_translation(4, centre);
                    return true;
                }
                _ => {
                    let near = self.bonds[h].g_node;
                    if self.geometry(near).kind == GeometryKind::POINT
                        && self.an_alias_parametric(self.far_reference(h))
                    {
                        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                        if let Some(data) = self.parameter_data(pair, normal) {
                            info.set_translation(3, data.direction);
                            return true;
                        }
                    }
                }
            }
        }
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
