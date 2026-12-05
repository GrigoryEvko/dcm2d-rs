//! The resolve and the compute of a scalable set with members (slots 174 and 185, task C.1jl):
//! `DCM2_scalable_set_g_node::resolve` (0x73bee0, the type 7) and `DCM2_ani_scalable_set_g_node::resolve` (0x2751a0,
//! the types 8 and 9) with the code 4, or the code 23 of a uni- or a bi-scalable set, and
//! `DCM2_scalable_set_g_node::compute` (0x737a20) and `DCM2_ani_scalable_set_g_node::compute` (0x275f70).
//!
//! The steps of the resolve in the original:
//!
//! 1. A scalable set: `remove_fixed_geometries(U, D)` (0x735610). The uni- and the bi-scalable sets do not call it.
//! 2. `DCM2_set_g_node::process_complete_resolve` (0x960330).
//! 3. `DCM2_non_rigid_set::create_scaling_bonds` (0x73bcc0).
//! 4. `DCM2_g_node::resolve_common(R)` (0x902ef0).
//! 5. Slot 173 (`DCM2_set_g_node::resolve_internal`, 0x963440).
//! 6. A scalable set: `DCM2_set_g_node::resolve_between_fixed_bonds` (0x904ac0 of each member).
//! 7. Slot 176 (`move_supports(U)`: 0x731f60 for a scalable set, 0x275310 for a uni- or a bi-scalable set).
//! 8. A uni- or a bi-scalable set: slot 75 (`DCM2_set_g_node::set_undo_for_dynamic(false, false, true)`, 0x964820).

use dcm_frustum::app::Application;

use super::compute::NOT_GEOMETRY_BITS;
use super::nodes::{Bond, DNode, GNode, RNode};
use super::set_node::SetKind;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, move_to_head, move_to_list, nodes_of};
use crate::model::status::TStatus;

/// The bit 1 of d node +296: a between-fixed d node.
const D_BETWEEN_FIXED: u32 = 2;
/// The internal status `RESOLVED`.
const RESOLVED: i32 = 11;
/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;
/// The option 10210: `compute_set` of a scalable set fixes its scaling centre geometry for the compute.
const SCALING_CENTRE_OPTION: i32 = 10210;
/// The geometry type of a conic member, whose slot 76 (`degenerate_conic`) has no port here.
const CONIC: i32 = 6;
/// The type bits of a set g node (`DCM2_set_g_node` and its subclasses).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// Panic for a path of the resolve that has no port.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} in the resolve of a scalable set with members ({address:#x}) comes with task C.1jl")
}

impl<F: Application> System<F> {
    /// Slot 174 of the scalable, uni-scalable, or bi-scalable set `set` with members, after its code 4 (or 23 for a
    /// uni- or a bi-scalable set). Refer to the module documentation for the steps. O(m · b) in the members and their
    /// bonds.
    ///
    /// # Panics
    ///
    /// For a fixed member that `remove_fixed_geometries` removes, for a scaling bond that `create_scaling_bonds`
    /// makes, for a member that is a set, and for the panics of the steps.
    pub(crate) fn scalable_set_resolve(&mut self, p: Id<Partition>, set: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        let kind = self.app_set_data(set).kind;
        if kind == SetKind::Scalable {
            self.scalable_remove_fixed_geometries(set);
        }
        self.non_rigid_process_complete_resolve(set);
        self.create_scaling_bonds(set);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[set].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.set_node_status(set, RESOLVED);
        self.resolve_internal(set);
        for m in self.set_members(set) {
            if self.g_nodes[m].radius_bonds.is_some() {
                self.resolve_internal(m);
            }
        }
        if kind == SetKind::Scalable {
            for m in self.set_members(set) {
                let list = self.g_nodes[m].bonds;
                for h in nodes_of(&self.bonds, &self.bond_lists, list) {
                    let d = self.bonds[h].d_node;
                    if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 {
                        self.set_d_status(d, RESOLVED);
                    }
                }
            }
        }
        self.scalable_set_move_supports(p, set, unknown);
        if kind.anisotropic() {
            self.scalable_set_clear_undo_for_dynamic(set);
        }
    }

    /// `DCM2_scalable_set_g_node::remove_fixed_geometries(U, D)` (0x735610): `analyse_fixed_dofs(set, true)` gives the
    /// case (the dword +12). The cases 1 and 9 (the test `(case & ~8) == 1`) remove nothing. O(m + l² + p).
    ///
    /// # Panics
    ///
    /// For the cases 2 thru 8: `classify_unique_fixed_members` (0x96a8a0) and `remove_node_and_constrain` (0x96a710)
    /// have no port.
    fn scalable_remove_fixed_geometries(&self, set: Id<GNode>) {
        let case = self.analyse_fixed_dofs(set, true).word_12;
        if case & !8 != 1 {
            not_ported(
                &format!("remove_fixed_geometries with the fixed case {case}"),
                0x73_5610,
            );
        }
    }

    /// `DCM2_set_g_node::process_complete_resolve()` (0x960330) of a scalable set. O(m · b).
    ///
    /// 1. `remove_depth` of each member: no member has a depth (+448) in the port.
    /// 2. `set_root_number(0)` of the set.
    /// 3. Each member with a really active bond (`no_really_active(false)` gives `false`), from the head, goes to the
    ///    head of the member list (`DCM2_node::move_to_head`).
    /// 4. Slot 96 (`set_member_statuses(11, false)`): slot 29 of each member.
    /// 5. Slot 181 (`DCM2_set_g_node::passify_all_active`) is `DCM2_set_utils::passify_active_bonds` (0x9671a0) of the
    ///    member list. Slot 111 of the set (`a_non_rigid_set`) is `true`: each member gets slot 181
    ///    ([`Self::passify_all_active`]), and a member with an active radius bond (`no_radius_active` gives `false`)
    ///    gets `set_radius_resolved` (0x5e45d0): the r node of the head radius bond gets the status 11.
    fn non_rigid_process_complete_resolve(&mut self, set: Id<GNode>) {
        self.g_nodes[set].root_number = 0;
        for m in self.set_members(set) {
            if !self.no_really_active(m) {
                move_to_head(&mut self.g_nodes, &mut self.g_lists, m);
            }
        }
        for m in self.set_members(set) {
            self.set_node_status(m, RESOLVED);
        }
        for m in self.set_members(set) {
            self.passify_all_active(m);
            let node = &self.g_nodes[m];
            if let Some(list) = node.radius_bonds
                && node.radius_bond_counts.0[0] != 0
            {
                let head = self.radius_bond_lists[list]
                    .head()
                    .expect("an active radius bond count has a head radius bond");
                let r = self.radius_bonds[head].r_node;
                self.set_r_status(r, RESOLVED);
            }
        }
    }

    /// `DCM2_non_rigid_set::create_scaling_bonds()` (0x73bcc0). The port has no localised solving mode, thus the walk
    /// runs: each of the active bonds of each member, from the head. A d node that is directed (slot 82) and within
    /// the set (slot 263), seen for the first time, gives its renormalise d node (slot 162). If that node is not
    /// within the set, a new `DCM2_scaling_d_node` goes into the system dimension list. O(m · b).
    ///
    /// # Panics
    ///
    /// For a directed d node within the set: the renormalise d node and the scaling d node have no port.
    fn create_scaling_bonds(&self, set: Id<GNode>) {
        for m in self.set_members(set) {
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if self.d_directed(d) && self.within_set(d) {
                    not_ported(
                        "create_scaling_bonds of a directed d node within the set (DCM2_scaling_d_node)",
                        0x73_bcc0,
                    );
                }
            }
        }
    }

    /// Slot 176 (`move_supports(U)`) of a scalable set (0x731f60) or of a uni- or a bi-scalable set (0x275310): the two
    /// functions are the same. Each member with a really active bond, from the head, gives each of its active bonds
    /// to `DCM2_set_utils::move_support` ([`Self::set_utils_move_support`]). O(m · b).
    fn scalable_set_move_supports(&mut self, p: Id<Partition>, set: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        for m in self.set_members(set) {
            if self.no_really_active(m) {
                continue;
            }
            for h in self.active_bonds(m) {
                self.set_utils_move_support(p, h, unknown);
            }
        }
    }

    /// `DCM2_set_utils::move_support(h, U)` (0x967250) of the bond `h`. O(n) in the nodes that the moves reach.
    ///
    /// 1. Slot 61 (`free_subgraph`) and slot 63 (`move_dependent(U)`) of the d node D of the bond.
    /// 2. A D with no bit 1 of +296 and not on a curve length: a D within the set (slot 263) of the type 25 sets the
    ///    root number −1 of its solve object and moves it. A D that is not within the set gives slot 177
    ///    (`move_now_resolvable_to_unknown_list(U)`) of the graph node of the pair bond, if the two bonds have
    ///    different graph nodes.
    ///
    /// # Panics
    ///
    /// For a D of the type 25 within the set: the solve object (slot 305) has no port.
    fn set_utils_move_support(&mut self, p: Id<Partition>, h: Id<Bond>, unknown: Id<NodeList<GNode>>) {
        let d = self.bonds[h].d_node;
        self.d_free_subgraph(d);
        self.d_move_dependent(p, d, unknown);
        if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 || self.on_curve_length(d) {
            return;
        }
        if self.within_set(d) {
            if self.d_nodes[d].kind == ConstraintKind(25) {
                not_ported("the solve object of a d node of the type 25 in move_support", 0x96_7250);
            }
            return;
        }
        let own = self.graph_node(self.bonds[h].g_node);
        let pair = self.bonds[h].pair.expect("a bond of a d node has its pair bond");
        let other = self.graph_node(self.bonds[pair].g_node);
        if own != other {
            let _ = self.move_now_resolvable_to_unknown_list(p, other, unknown);
        }
    }

    /// Slot 75 of a uni- or a bi-scalable set with (false, false, true) (`DCM2_set_g_node::set_undo_for_dynamic`,
    /// 0x964820): slot 75 of each member with (false, false, false), then `DCM2_g_node::set_undo_for_dynamic` of the
    /// set. The split sets of `stack_all_split_sets` (0x604bf0) are only the set itself, which the loop skips. A
    /// geometry with none of the type bits 0xA703800 gets bit 0 of +372 cleared (slot 41, 0x5b0440). O(m).
    ///
    /// # Panics
    ///
    /// For a member that is a set g node (its own slot 75).
    fn scalable_set_clear_undo_for_dynamic(&mut self, set: Id<GNode>) {
        for m in self.set_members(set).into_iter().chain(core::iter::once(set)) {
            let geometry = self.geometry_mut(m);
            if m != set && geometry.type_bit & SET_TYPE_BITS != 0 {
                not_ported("slot 75 of a member that is a set", 0x96_4820);
            }
            if geometry.type_bit & NOT_GEOMETRY_BITS == 0 {
                geometry.flags_372 &= !1;
            }
        }
    }

    /// Slot 185 (`compute(args)`) of the scalable, uni-scalable, or bi-scalable set `set` with members:
    /// `DCM2_scalable_set_g_node::compute` (0x737a20) or `DCM2_ani_scalable_set_g_node::compute` (0x275f70). O(m · b)
    /// plus the compute of a bi-scalable set.
    ///
    /// 1. With the incremental argument (byte +2), `mark_incremental`.
    /// 2. The root −1 gives the status 13 and `true`.
    /// 3. Slot 226 (`regenerate_parametrics`, 0x95ccd0) acts only on a member that is not fixed (+140) and is a
    ///    regenerated parametric (`a_regenerated_parametric(false)`).
    /// 4. `compute_set`: a scalable set (0x7378a0) and a uni- or a bi-scalable set (0x275d00) go to
    ///    `compute_set_with_centre` without the scaling centre option 10210 or without a centre geometry. Refer to
    ///    [`Self::scalable_compute_set_with_centre`].
    /// 5. A result `false` gives `false`. Then slot 76 (`unacceptable_geometry_solution`, 0x95cf70, the members) of a
    ///    scalable set, or slot 378 (`scale_disallowed`) of a uni- or a bi-scalable set: `true` gives `false`.
    /// 6. The status 13, slot 77 (`set_t_statuses(1)`, 0x732050: each member that is not fixed, then the set, gets
    ///    the worse t status), and slot 186 (`restore_graph`, [`Self::set_node_restore_graph`]). The result is
    ///    `true`.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric member that is not fixed, for the option 10210 with a centre geometry, for a
    /// conic member of a scalable set, and for the panics of [`Self::scalable_compute_set_with_centre`].
    pub(crate) fn scalable_set_compute(&mut self, set: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        let kind = self.app_set_data(set).kind;
        if args.incremental {
            self.mark_incremental(set);
        }
        if self.g_nodes[set].root_number == -1 {
            self.set_node_status(set, UNDER_DEF);
            return true;
        }
        let members = self.set_members(set);
        if members
            .iter()
            .any(|&m| self.g_nodes[m].fixed.0 != 0 && self.a_regenerated_parametric(m, false))
        {
            not_ported(
                "regenerate_parametrics (slot 226, 0x95ccd0) of a regenerated parametric member",
                0x95_ccd0,
            );
        }
        let centre = self.globals.options.flag(SCALING_CENTRE_OPTION)
            && !self.app_set_data(set).scaling_centre_geometry.is_null();
        if centre {
            not_ported(
                "compute_set with the scaling centre geometry of the option 10210",
                0x73_78a0,
            );
        }
        let computed = if kind.anisotropic() {
            self.ani_scalable_compute_set(set, args)
        } else {
            self.scalable_compute_set_with_centre(set, args, false)
        };
        if !computed {
            return false;
        }
        let unacceptable = match kind {
            SetKind::Scalable => {
                if members.iter().any(|&m| self.geometry(m).kind.0 == CONIC) {
                    not_ported("degenerate_conic of a conic member (slot 76, 0x95cf70)", 0x73_7a20);
                }
                false
            }
            SetKind::UniScalable => self.uni_scale_disallowed(set),
            SetKind::BiScalable => self.bi_scale_disallowed(set),
            SetKind::Rigid => unreachable!("a rigid set has its own compute"),
        };
        if unacceptable {
            return false;
        }
        self.set_node_status(set, UNDER_DEF);
        self.set_t_statuses(set, TStatus::Resolution);
        self.set_node_restore_graph(set);
        true
    }

    /// `compute_set_with_centre`: slot 376 of a uni- or a bi-scalable set with the argument `centre_fixed`, or
    /// `DCM2_scalable_set_g_node::compute_set_with_centre(args, false)` (0x7372e0). O(m · b).
    ///
    /// The count N is the result of `find_bonds_on_set` ([`Self::scalable_bonds_on_set`]) plus the active radius
    /// bonds of the set (+176, +52 is 0). A scalable set (0x7372e0) or a uni-scalable set (0x73a090) with N = 0 gives
    /// `true` and no transform. A bi-scalable set (0x2b9170), and a uni-scalable set with N more than 0 and no
    /// renormalised bond, go to the numeric compute ([`Self::compute_ani_scalable_set_numerically`]).
    ///
    /// # Panics
    ///
    /// For a scalable set with N more than 0 (the transform from the bonds on the set), for a scalable renormalised
    /// bond of a member, and for the panics of the numeric compute.
    pub(super) fn scalable_compute_set_with_centre(
        &mut self,
        set: Id<GNode>,
        args: &crate::compute::ComputeArgs,
        centre_fixed: bool,
    ) -> bool {
        let kind = self.app_set_data(set).kind;
        if kind == SetKind::BiScalable {
            return self.compute_ani_scalable_set_numerically(set, args, centre_fixed);
        }
        let found = self.find_bonds_on_set(set);
        let mut count = found.count;
        // The active radius bonds of the set (+176, +52 is 0) count each, and the last one gives its r node.
        let mut radius = None;
        if let Some(list) = self.g_nodes[set].radius_bonds {
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                if !self.radius_bonds[h].passive {
                    count += 1;
                    radius = Some(self.radius_bonds[h].r_node);
                }
            }
        }
        if count == 0 {
            return true;
        }
        if kind == SetKind::UniScalable {
            // 0x73a090: N more than 1, or no renormalised bond, goes to the numeric compute. The centre (+672, else
            // +680) and the direction of the set that the function reads first are used only on the path of the
            // renormalised bond.
            if count != 1 || found.renormalised.is_none() {
                return self.compute_ani_scalable_set_numerically(set, args, centre_fixed);
            }
            not_ported(
                "the transform of a uni-scalable set from its renormalised bond (scaling_from_*_split, 0x73a020)",
                0x73_a090,
            );
        }
        let transform = transform_from_bonds(&found, count, radius.is_some(), |h| {
            self.d_nodes[self.bonds[h].d_node].flags & 0x20 != 0
        });
        // The scale starts at 1.0, or at the value of the last radius r node of the set (slot 40, then
        // `DCM2_dimension_data::value`).
        let scale = radius.map_or(1.0, |r| self.r_nodes[r].data.value());
        if found.internal.is_some() {
            not_ported(
                "find_scaling_from_internal_bond of compute_set_with_centre (0x736440)",
                0x73_72e0,
            );
        }
        if found.renormalised.is_some() {
            not_ported(
                "find_scaling_from_renormalised_bond of compute_set_with_centre (0x736610)",
                0x73_72e0,
            );
        }
        // `min_scaling` (0x967240) is 100 times the angular resolution, with `comisd` and `ja` (0x737451).
        if self.globals.resolutions.angular * 100.0 > scale.abs() {
            self.g_nodes[set].flags |= SCALE_TOO_SMALL;
            return false;
        }
        if !transform {
            not_ported(
                "compute_scalable_set_numerically of compute_set_with_centre (0x737180)",
                0x73_72e0,
            );
        }
        not_ported(
            "the transform of compute_set_with_centre from the angle, the minimum distance, and the position bonds \
             (0x736750, 0x736990, 0x736bb0)",
            0x73_72e0,
        );
    }

    /// `find_bonds_on_set` of a scalable set (`DCM2_scalable_set_g_node::find_bonds_on_set`, 0x735a90) or of a
    /// uni-scalable set (`DCM2_uni_scalable_set_g_node::find_bonds_on_set`, 0x7382c0). O(m · b).
    ///
    /// Each member, from the head:
    ///
    /// 1. A scalable renormalised bond R ([`Self::scalable_renormalised_bond`]) whose two bonds are active (+52 is 0)
    ///    counts R one time, and no other bond of the member. R is the renormalised bond of the result if the
    ///    distance partner of R (0x408260) has the set `set`.
    /// 2. Else a member with a really active bond (a scalable set: `no_really_active_d_or_r`, a uni-scalable set:
    ///    `no_really_active`) counts each d node D of its active bonds one time, if D has no bit 1 of +296 and is not
    ///    on a curve length. The last D of each class is kept:
    ///    - A scalable set: an angle (the type 49, or slot 204 `angle(true)`) is the angle bond, a D within the set
    ///      (slot 263) is the internal node, a position bond (a COINCIDENT with bit 0x20 and a point partner with a
    ///      fixed p node, or a COINCIDENT or a type 78 with bit 0 or the bit 0x20 and a point partner, the first one)
    ///      is the position bond, and a minimum d node of a point and a point partner is the minimum bond.
    ///    - A uni-scalable set: a D within the set is the internal node, an angle (slot 204 `angle(true)`) is the
    ///      angle bond, and a COINCIDENT with a point partner is the position bond if its p node is fixed (bit 0x20),
    ///      or else if the partner is fixed (+140 is 0) and the member is a point.
    /// 3. The member of a scalable set then counts the r node of each of its active radius bonds one time, and the
    ///    last one is the internal node.
    fn find_bonds_on_set(&self, set: Id<GNode>) -> BondsOnSet {
        let scalable = self.app_set_data(set).kind == SetKind::Scalable;
        let mut seen_d = std::collections::HashSet::new();
        let mut seen_r = std::collections::HashSet::new();
        let mut found = BondsOnSet::default();
        let point = |g: Id<GNode>| self.geometry(g).kind.0 == 0;
        for m in self.set_members(set) {
            if let Some(r) = self.scalable_renormalised_bond(set, m)
                && self.d_nodes[r].bonds.iter().all(|&h| !self.bonds[h].passive)
            {
                if seen_d.insert(r) {
                    found.count += 1;
                    let [a, b] = self.d_nodes[r].bonds.map(|h| self.bonds[h].g_node);
                    let partner = if b == m {
                        Some(a)
                    } else if a == m {
                        Some(b)
                    } else {
                        None
                    };
                    if partner.and_then(|g| self.my_set(g)) == Some(set) {
                        found.renormalised = Some(r);
                    }
                }
                continue;
            }
            let active = if scalable {
                !self.no_really_active(m) || self.has_active_radius_bond(m)
            } else {
                !self.no_really_active(m)
            };
            if !active {
                continue;
            }
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 || self.on_curve_length(d) || !seen_d.insert(d) {
                    continue;
                }
                found.count += 1;
                let node = &self.d_nodes[d];
                let (kind, flags) = (node.kind.0, node.flags);
                let partner = self.other_node(h);
                let fixed_p_node = || {
                    self.parameter_node_of_bond(m, h)
                        .is_some_and(|p| self.p_nodes.nodes[p].fixed.0 == 0)
                };
                if scalable {
                    if kind == 49 || self.d_angle_true(d) {
                        found.angle = Some(h);
                    } else if self.within_set(d) {
                        found.internal = Some(InternalNode::D(d));
                    } else if kind == 6 && flags & 0x20 != 0 && point(partner) {
                        if fixed_p_node() {
                            found.position = Some(h);
                        }
                    } else if (flags & 1 != 0 || kind == 78) && point(partner) && found.position.is_none() {
                        found.position = Some(h);
                    } else if self.is_a_minimum(d) && point(m) && point(partner) {
                        found.minimum = Some(h);
                    }
                } else if self.within_set(d) {
                    found.internal = Some(InternalNode::D(d));
                } else if self.d_angle_true(d) {
                    found.angle = Some(h);
                } else if kind == 6 && point(partner) {
                    let position = if flags & 0x20 != 0 {
                        fixed_p_node()
                    } else {
                        self.g_nodes[partner].fixed.0 == 0 && point(m)
                    };
                    if position {
                        found.position = Some(h);
                    }
                }
            }
            if scalable && let Some(list) = self.g_nodes[m].radius_bonds {
                let n = usize::try_from(self.g_nodes[m].radius_bond_counts.0[0]).unwrap_or(0);
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                    .into_iter()
                    .take(n)
                {
                    let r = self.radius_bonds[h].r_node;
                    if seen_r.insert(r) {
                        found.count += 1;
                        found.internal = Some(InternalNode::R(r));
                    }
                }
            }
        }
        found
    }

    /// `DCM2_d_node::angle(true)` (slot 204): the base function (0x3fe120) also accepts the types 49 and 73. A rigid
    /// star d node (0x9cb970) ignores the argument. O(1).
    fn d_angle_true(&self, d: Id<DNode>) -> bool {
        if self.rigid_star_data_of_d(d).is_some() {
            return self.slot_204_angle(d);
        }
        matches!(self.d_nodes[d].kind.0, 49 | 73) || self.slot_204_angle(d)
    }

    /// `DCM2_g_node::scalable_renormalised_bond()` (0x8fcd80) of the member `m` of the non-rigid set `set`. O(b).
    ///
    /// A set of the type 10 gives `None`. Else the first bond of `m`, from the head, whose partner has the set `set`,
    /// whose d node is renormalised (slot 82, [`Self::d_directed`]), and whose type is 0, 43, or 1 (the type 1 only
    /// for a uni- or a bi-scalable set) gives slot 161 (`renormalise_d_node`) of its d node: the d node itself, because
    /// slot 82 is `true` only for a `DCM2_renormalise_d_node` (0x3fe250 in its vtable, 0x3fe260 with the result null
    /// in the vtable of `DCM2_d_node`).
    fn scalable_renormalised_bond(&self, set: Id<GNode>, m: Id<GNode>) -> Option<Id<DNode>> {
        if self.geometry(set).kind.0 == 10 {
            return None;
        }
        let ani = self.app_set_data(set).kind.anisotropic();
        let list = self.g_nodes[m].bonds;
        nodes_of(&self.bonds, &self.bond_lists, list).into_iter().find_map(|h| {
            let d = self.bonds[h].d_node;
            let partner = self.other_node(h);
            let t = self.d_nodes[d].kind.0;
            (self.my_set(partner) == Some(set) && self.d_directed(d) && (t == 0 || t == 43 || (ani && t == 1)))
                .then_some(d)
        })
    }
}

/// The decision of `DCM2_scalable_set_g_node::compute_set_with_centre` (0x7372e0) between the transform from the bonds
/// on the set (`true`) and the numeric compute (`false`). `count` is the count of the bonds on the set and of the active
/// radius bonds of the set, and `radius` tells if the set has an active radius bond. `coincident_with_p_node` gives bit
/// 0x20 of +296 of the d node of a bond. O(1).
///
/// With a renormalised bond: one bond, or two bonds with an angle or a position bond, or three bonds (the third
/// case). Without a renormalised bond, one bond gives `true` if it is internal, an angle, a radius, or a position bond.
/// Two bonds give `true` for an internal and an angle bond, or for an angle bond and a radius, else they need a
/// position bond and an angle bond or a radius. The third case, for three bonds or more: an angle bond, three bonds,
/// and a position bond with bit 0x20 or with a radius or a minimum distance bond.
fn transform_from_bonds(
    found: &BondsOnSet,
    count: i32,
    radius: bool,
    coincident_with_p_node: impl Fn(Id<Bond>) -> bool,
) -> bool {
    let (angle, position) = (found.angle.is_some(), found.position.is_some());
    // LABEL_50 (0x7372e0): a position bond, and a radius (v14) or an angle bond.
    let label_50 = |v14: bool| position && (v14 || angle);
    // LABEL_10: an angle bond and three bonds, then a position bond with bit 0x20, a radius (v14), or a minimum
    // distance bond.
    let label_10 = |v14: bool| {
        angle
            && count == 3
            && found
                .position
                .is_some_and(|h| coincident_with_p_node(h) || v14 || found.minimum.is_some())
    };
    if found.renormalised.is_some() {
        return match count {
            1 => true,
            2 => angle || position,
            _ => label_10(true),
        };
    }
    if count == 1 {
        return found.internal.is_some() || angle || radius || position;
    }
    if count != 2 {
        return label_10(radius);
    }
    match (found.internal.is_some(), angle) {
        (true, true) => true,
        (false, true) if radius => true,
        _ => label_50(radius),
    }
}

/// Bit 20 of the flag word +488 of a scalable set: `compute_set_with_centre` (0x7372e0) found a scale that is less
/// than `min_scaling`, or no scale from the renormalised bond.
const SCALE_TOO_SMALL: u32 = 0x10_0000;

/// The node of the internal bond of `find_bonds_on_set`: a d node within the set, or the r node of a radius bond.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum InternalNode {
    /// A d node within the set (slot 263)
    D(Id<DNode>),
    /// The r node of an active radius bond of a member
    R(Id<RNode>),
}

/// The outputs of `find_bonds_on_set` (0x735a90, 0x7382c0).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct BondsOnSet {
    /// The result: the count of the d nodes and the r nodes on the set
    count: i32,
    /// The renormalised bond whose distance partner is in the set (the first output)
    renormalised: Option<Id<DNode>>,
    /// The internal node (the second output)
    internal: Option<InternalNode>,
    /// The angle bond (the third output)
    angle: Option<Id<Bond>>,
    /// The position bond (the fourth output)
    position: Option<Id<Bond>>,
    /// The minimum distance bond (the fifth output, only for a scalable set)
    minimum: Option<Id<Bond>>,
}

#[cfg(test)]
mod tests {
    use super::{BondsOnSet, InternalNode, transform_from_bonds};
    use crate::model::arena::Arena;
    use crate::system::nodes::{Bond, DNode};

    /// A bond id for the fixture. The decision reads only the presence of the bonds.
    fn bond() -> crate::model::arena::Id<Bond> {
        Arena::<Bond>::new().next_id()
    }

    /// Return the decision with no bit 0x20 on the position bond.
    fn decide(found: &BondsOnSet, radius: bool) -> bool {
        transform_from_bonds(found, found.count, radius, |_| false)
    }

    #[test]
    fn one_bond_gives_the_transform_for_each_class_but_an_unknown_bond() {
        let unknown = BondsOnSet {
            count: 1,
            ..BondsOnSet::default()
        };
        assert!(!decide(&unknown, false));
        assert!(decide(&unknown, true));
        for found in [
            BondsOnSet {
                angle: Some(bond()),
                ..unknown
            },
            BondsOnSet {
                position: Some(bond()),
                ..unknown
            },
            BondsOnSet {
                internal: Some(InternalNode::D(Arena::<DNode>::new().next_id())),
                ..unknown
            },
        ] {
            assert!(decide(&found, false));
        }
    }

    #[test]
    fn two_bonds_need_an_angle_with_a_position_an_internal_node_or_a_radius() {
        let angle = BondsOnSet {
            count: 2,
            angle: Some(bond()),
            ..BondsOnSet::default()
        };
        assert!(!decide(&angle, false));
        assert!(decide(&angle, true));
        assert!(decide(
            &BondsOnSet {
                position: Some(bond()),
                ..angle
            },
            false
        ));
        let position = BondsOnSet {
            angle: None,
            position: Some(bond()),
            ..angle
        };
        assert!(!decide(&position, false));
        assert!(decide(&position, true));
    }

    #[test]
    fn three_bonds_need_an_angle_and_a_position_bond_with_a_scale_source() {
        let found = BondsOnSet {
            count: 3,
            angle: Some(bond()),
            position: Some(bond()),
            ..BondsOnSet::default()
        };
        assert!(!decide(&found, false));
        assert!(transform_from_bonds(&found, 3, false, |_| true));
        assert!(decide(&found, true));
        assert!(decide(
            &BondsOnSet {
                minimum: Some(bond()),
                ..found
            },
            false
        ));
        assert!(!decide(&BondsOnSet { count: 4, ..found }, true));
    }

    #[test]
    fn a_renormalised_bond_with_two_bonds_needs_an_angle_or_a_position_bond() {
        let found = BondsOnSet {
            count: 2,
            renormalised: Some(Arena::<DNode>::new().next_id()),
            ..BondsOnSet::default()
        };
        assert!(!decide(&found, true));
        assert!(decide(&BondsOnSet { count: 1, ..found }, false));
        assert!(decide(
            &BondsOnSet {
                position: Some(bond()),
                ..found
            },
            false
        ));
    }
}
