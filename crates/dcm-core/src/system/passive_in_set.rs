//! The passive members of the sets: `DCM2_move_passive_in_set` (0x79a370, decompiled line 407 of
//! `prune_overconstrained`), `DCM2_restore_passive_in_set` (0x79a460, decompiled line 2285), and the object
//! `DCM2_passive_in_set_repository` (constructor 0x79b9b0, task C.1ev).
//!
//! A member of an application set that only has constraints to the other members of its set (a passive member) does
//! not change the solve of the set. Before the rules, `move_passive_set_members` (0x960b20) of each set with members
//! makes a repository (the set +656), and `store_passive_set_members` (0x79ba60) takes the passive members out of the
//! set:
//!
//! 1. Three flags hold the members that stay: the dependees of the members (`flag_dependees_in_set`), the lines through
//!    a point with an active COINCIDENT or an active symmetry (`flag_useful_lines_in_set`), and the points at an
//!    intersection of two lines with active COINCIDENTs, the points concentric to a circle with an active CONCENTRIC,
//!    and the centre of a scalable set (`flag_useful_points_in_set`).
//! 2. `stack_passive_in_set` (0x79b750) stacks the points and the lines that no flag holds and that are passive in
//!    the set (`is_passive_in_set`, 0x79b630), from the tail of the member list.
//! 3. Each stacked member, from the top of the stack, loses its identity class and its equivalence classes, and its
//!    active bonds and their pairs become passive. The member leaves the set (`remove_set`) and goes to the list
//!    "passified_set_members" of the repository, a `DCM2_set_g_node_list` of the set: thus `my_set` of the member
//!    stays the set. The bit 0x8000 of the flag word +488 goes on, which `DCM2_d_node::ignore` (0x40b290) reads.
//!
//! A repository with no stacked member is deleted at once. After the rules, `restore_passive_set_members` (0x79c270)
//! puts the members back at their positions in the member list, makes their bonds active, and gives them the
//! identity, the concentric, and the parallel classes of the members that stayed.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::effectively_fixed::geometries_coincident;
use super::failure::rig::{geometries_concentric, geometries_perpendicular};
use super::nodes::{Bond, FixedState, GNode};
use super::{Partition, System};
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};

/// The bit 0 of d node +296: an identity d node.
const D_IDENTITY: u32 = 1;
/// The bit 1 of d node +296: a d node between two fixed geometries, or between two members of a set.
const D_BETWEEN_FIXED: u32 = 2;
/// The bit 0x20 of g node +488, which `stack_passive_in_set` (0x79b750) tests.
const G_FLAG_20: u32 = 0x20;
/// The bit 0x8000 of g node +488: a member in the repository of its set.
const G_PASSIVE_IN_SET: u32 = 0x8000;
/// The constraint type 40 of a symmetry star d node, of `store_all_active(40)` in
/// `flag_lines_through_active_symmetric_points_in_set` (0x79aaa0).
const SYMMETRY_STAR: ConstraintKind = ConstraintKind(40);

/// A `DCM2_passive_in_set_repository` (0x79b9b0) of a set with stored members.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PassiveRepository {
    /// The list "passified_set_members" (+32): a `DCM2_set_g_node_list` of the set, thus in [`System::set_lists`]
    pub list: Id<NodeList<GNode>>,
    /// The stack +1088 of the stored members: the last stored member is the top (the end)
    pub members: Vec<Id<GNode>>,
    /// The stack +2144: for each stored member, the node before it (+24) at the store, or `None` for the head of the
    /// member list
    pub positions: Vec<Option<Id<GNode>>>,
    /// The stack +3200: for each stored member, the active bonds that the store made passive, in the list order, or
    /// `None` for a member with no active bond (the original deletes the empty stack)
    pub bonds: Vec<Option<Vec<Id<Bond>>>>,
}

/// The counts that `DCM2_restore_passive_in_set(list, a1, a2, a3, a4, a5)` (0x79a460) of the decompiled line 2285
/// of `prune_overconstrained` reads and writes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RestoreCounts {
    /// `a1`: the identity class count (the partition +2508)
    pub identities: i32,
    /// `a2`: the class count of `prune_equivalent` (the result of the function)
    pub classes: i32,
    /// `a3`: the sum of the parallel counts of `partition_geometry`
    pub sum: i32,
    /// `a4`: the class count of the distances and the equal radii
    pub radius_classes: i32,
}

impl<F: Application> System<F> {
    /// `DCM2_move_passive_in_set(unknown_list)` (0x79a370, decompiled line 407 of `prune_overconstrained`). The result
    /// is `true` if `move_passive_set_members` (0x960b20) of a set gives `true`. O(n + m·b) in the nodes, the members,
    /// and their bonds.
    ///
    /// Each application set of the unknown list ([`Self::rule_sets`]) with a member gets a new repository
    /// ([`PassiveRepository`]) in place of its old one, and `store_passive_set_members`
    /// ([`Self::store_passive_set_members`]). A store with the result `false` deletes the repository.
    pub(crate) fn move_passive_in_set(&mut self, p: Id<Partition>) -> bool {
        let mut moved = false;
        for set in self.rule_sets(p) {
            if self.set_members(set).is_empty() {
                continue;
            }
            let repository = self.store_passive_set_members(set);
            moved |= repository.is_some();
            self.app_set_data_mut(set).passive = repository.map(Box::new);
        }
        moved
    }

    /// `DCM2_passive_in_set_repository::store_passive_set_members()` (0x79ba60) of `set`: the repository with the
    /// stored members, or `None` for the result `false` (no member, or no stacked member). O(m·b) in the members and
    /// their bonds.
    ///
    /// The flags and the stack come first (refer to the module documentation). Then each member M from the top of the
    /// stack:
    ///
    /// 1. The identity class (+144) becomes 0, and `DCM2_g_node::reset_equivalence_classes` (0x5e82e0) clears the
    ///    classes +148 thru +163.
    /// 2. A stack of the first c bonds of the bond list (+168), with c the active count (+16). Each bond from the top
    ///    of that stack, then its pair (+64), gets `DCM2_h_node::passify` (0x61db80). The stack goes onto +3200.
    /// 3. The node before M (+24) goes onto +2144, or null if M is the head of the member list.
    /// 4. `DCM2_g_node::remove_set` (0x5e73c0): M leaves the application members of its original set. Slot 20
    ///    (`move_to_list`) puts M at the head of the list "passified_set_members".
    /// 5. M goes onto +1088, and the bit 0x8000 of +488 goes on.
    fn store_passive_set_members(&mut self, set: Id<GNode>) -> Option<PassiveRepository> {
        let set_list = self.set_members_list(set);
        if self.g_lists[set_list].is_empty() {
            return None;
        }
        let dependees = self.flag_dependees_in_set(set);
        let mut lines = HashSet::new();
        self.flag_lines_through_active_point_in_set(set, &mut lines);
        self.flag_lines_through_active_symmetric_points_in_set(set, &mut lines);
        let points = self.flag_useful_points_in_set(set);
        let mut stack = self.stack_passive_in_set(set, [&dependees, &lines, &points]);
        if stack.is_empty() {
            return None;
        }
        let list = self.g_lists.insert(NodeList::new());
        self.set_lists.insert(list, set);
        let mut repository = PassiveRepository {
            list,
            members: Vec::new(),
            positions: Vec::new(),
            bonds: Vec::new(),
        };
        while let Some(m) = stack.pop() {
            self.g_nodes[m].identity_class = 0;
            self.reset_equivalence_classes(&[m]);
            let bonds = self.active_bonds(m);
            for &h in bonds.iter().rev() {
                self.passify_bond(h);
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
                self.passify_bond(pair);
            }
            repository.bonds.push((!bonds.is_empty()).then_some(bonds));
            let head = self.g_lists[set_list].head();
            let position = if head == Some(m) {
                None
            } else {
                self.g_nodes[m].links.prev()
            };
            repository.positions.push(position);
            self.remove_original_set(m);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, m, Some(list), None);
            repository.members.push(m);
            self.g_nodes[m].flags |= G_PASSIVE_IN_SET;
        }
        Some(repository)
    }

    /// `DCM2_g_node::remove_set()` (0x5e73c0): with origins (+240), `DCM2_g_node_origins::remove_set` (0x2795e0) and
    /// the write of null into the node data +24. The node leaves the application members of its original set. O(m).
    fn remove_original_set(&mut self, g: Id<GNode>) {
        if let Some(old) = self.g_nodes[g].original_set.take() {
            self.app_set_data_mut(old).app_members.retain(|&x| x != g);
        }
    }

    /// `DCM2_g_node::add_set(set)` (0x5e7320): the origins get the set (`DCM2_g_node_origins::add_set`, 0x2795b0,
    /// which calls slot 154 of the set, `add_application_g_node`), and the node data +24 gets the set. O(m).
    fn add_original_set(&mut self, g: Id<GNode>, set: Id<GNode>) {
        let data = self.app_set_data_mut(set);
        if !data.app_members.contains(&g) {
            data.app_members.push(g);
        }
        self.g_nodes[g].original_set = Some(set);
    }

    /// `flag_dependees_in_set(F)` (0x79a540): the nodes that the flag F holds. O(m·b) in the members and their bonds.
    ///
    /// Each member M from the head gets slot 128 (`set_flag_on_dependees(F, false)`) of the base g node, which calls
    /// slot 36 of its node data ([`Self::flag_node_data_dependees`]). Then a spline M (the type 5) flags each control
    /// point g node (slot 33 for i < slot 23, `n_control_points`) and the g node of each interpolation condition
    /// (`ic_list`, slot 50 of the spline data) that is not null.
    fn flag_dependees_in_set(&self, set: Id<GNode>) -> HashSet<Id<GNode>> {
        let mut flag = HashSet::new();
        for m in self.set_members(set) {
            self.flag_node_data_dependees(m, &mut flag);
            if self.geometry(m).kind == GeometryKind::SPLINE {
                let spline = self.spline(m);
                flag.extend(spline.control_nodes.iter().flatten().copied());
                flag.extend(spline.conditions.iter().filter_map(|c| c.g_node));
            }
        }
        flag
    }

    /// Slot 36 of the node data of `g` with `false` (`set_flag_on_dependees(F, false)`). O(b) in the bonds of `g`.
    ///
    /// - The conic node data (`DCM2_conic_g_node_data::set_flag_on_dependees`, 0x309b30): each control g node that
    ///   is not null, then the rho variable (node data +40) if it is not fixed (+140 is not 0), then the base function.
    /// - The base function (`DCM2_g_node_data::set_flag_on_dependees`, 0x795ff0): for a geometry of the type 4 to 6,
    ///   each bond of the bond list (+168) from the head whose d node has the type 15 or 24 and whose first bond (+120)
    ///   is on `g` flags the g node of the pair of that first bond.
    fn flag_node_data_dependees(&self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>) {
        if let Some(conic) = self.geometry(g).conic.as_deref() {
            flag.extend(conic.control_nodes.iter().flatten().copied());
            if let Some(v) = conic.rho_variable
                && self.g_nodes[v].fixed != FixedState::FIXED
            {
                flag.insert(v);
            }
        }
        if !matches!(self.geometry(g).kind.0, 4..=6) {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            if !matches!(d.kind.0, 15 | 24) {
                continue;
            }
            let first = d.bonds[0];
            if self.bonds[first].g_node == g {
                flag.insert(self.other_node(first));
            }
        }
    }

    /// The bonds of `store_all_active(kind)` of `g` ([`Self::store_active_bonds_of_kind`]) from the top of the stack,
    /// thus from the last pushed bond. O(n + b) in the identicals.
    fn kind_bonds_from_top(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut stack);
        stack.reverse();
        stack
    }

    /// `true` if the geometries of `g1` and `g2` are coincident: `DCM2_geometries_coincident(g1, g2, L, A)`
    /// (0x5c4ab0) with the linear and the angular resolutions of the manager globals (+88 and +96). O(1).
    fn passive_coincident(&self, g1: &BondGeometry, g2: &BondGeometry) -> bool {
        let r = self.globals.resolutions;
        geometries_coincident(g1, g2, r.linear, r.angular, &self.bond_globals())
    }

    /// `flag_lines_through_active_point_in_set(F)` (0x79a800): the lines of the set through a point with an active
    /// COINCIDENT to a line. O(m²·b) in the members and their bonds.
    ///
    /// For each point P of the members (the type 0) from the head, each bond of `store_all_active(6)` of P from the
    /// top of the stack whose d node is not between fixed geometries (bit 1 of +296 clear) and whose other end is a
    /// line: each line L of the members from the head with no flag that is coincident with P
    /// (`DCM2_geometries_coincident(P, L, L, A)`) gets the flag.
    fn flag_lines_through_active_point_in_set(&self, set: Id<GNode>, flag: &mut HashSet<Id<GNode>>) {
        for p in self.set_members(set) {
            if self.geometry(p).kind != GeometryKind::POINT {
                continue;
            }
            for h in self.kind_bonds_from_top(p, ConstraintKind::COINCIDENT) {
                if self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED != 0
                    || self.geometry(self.other_node(h)).kind != GeometryKind::LINE
                {
                    continue;
                }
                for l in self.set_members(set) {
                    if flag.contains(&l) || self.geometry(l).kind != GeometryKind::LINE {
                        continue;
                    }
                    if self.passive_coincident(&self.bond_geometry(p), &self.bond_geometry(l)) {
                        flag.insert(l);
                    }
                }
            }
        }
    }

    /// `flag_lines_through_active_symmetric_points_in_set(F)` (0x79aaa0): the lines of the set that are perpendicular
    /// to the line through two symmetric points of the set. O(m²·b) in the members and their bonds.
    ///
    /// For each point P of the members from the head, each bond of `store_all_active(40)` of P from the top of the
    /// stack whose d node is not between fixed geometries: Q is the star partner of the bond (`star_partner`,
    /// 0x61dd70). If Q is not in the identity class of P (the class of Q is 0 or less, or not the class of P), Q is a
    /// member of the set (`my_set`), and P and Q are not coincident: the new line N (`DCM2_line`, 0x5c9c10) goes
    /// through p (slot 50 of P with `true`) with the direction `D3U_normalise(q − p)`. Each line L of the members
    /// from the head with no flag that is perpendicular to N (`DCM2_geometries_perpendicular(L, N, L, A)`) and
    /// coincident with P or with Q gets the flag.
    fn flag_lines_through_active_symmetric_points_in_set(&self, set: Id<GNode>, flag: &mut HashSet<Id<GNode>>) {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        for p in self.set_members(set) {
            if self.geometry(p).kind != GeometryKind::POINT {
                continue;
            }
            for h in self.kind_bonds_from_top(p, SYMMETRY_STAR) {
                if self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED != 0 {
                    continue;
                }
                let q = self.star_partner(h);
                let class = self.g_nodes[q].identity_class;
                if (class > 0 && class == self.g_nodes[p].identity_class)
                    || self.my_set(q) != Some(set)
                    || self.passive_coincident(&self.bond_geometry(p), &self.bond_geometry(q))
                {
                    continue;
                }
                let at = self.bond_geometry(p).value(&view);
                let to = self.bond_geometry(q).value(&view);
                let direction = (to - at).normalised();
                let normal = BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point: at, direction });
                for l in self.set_members(set) {
                    if flag.contains(&l) || self.geometry(l).kind != GeometryKind::LINE {
                        continue;
                    }
                    let line = self.bond_geometry(l);
                    if geometries_perpendicular(&line, &normal, angular, &view)
                        && (self.passive_coincident(&self.bond_geometry(p), &line)
                            || self.passive_coincident(&self.bond_geometry(q), &line))
                    {
                        flag.insert(l);
                    }
                }
            }
        }
    }

    /// `flag_useful_points_in_set(F)` (0x79b560): the points at the intersections of two lines with active
    /// COINCIDENTs, the points concentric to a circle with an active CONCENTRIC, and the centre of a scalable set.
    /// O(m²·b) in the members and their bonds.
    ///
    /// 1. `flag_points_at_active_line_intersections_in_set` (0x79af50): for each line L of the members from the head,
    ///    each bond of `store_all_active(6)` of L from the top of the stack whose d node is not between fixed
    ///    geometries and whose other end P is a point: each bond of `store_all_active(6)` of P from the top whose
    ///    other end K is a line that is not in the identity class of L (the class of K is 0 or less, or not the class
    ///    of L) and whose set (`my_set`) is the set: each point X of the members from the head with no flag that is
    ///    coincident with L and with K gets the flag.
    /// 2. `flag_points_concentric_to_active_circles_in_set` (0x79b300): for each circle C (the types 2 and 12) of the
    ///    members from the head, each bond of `store_all_active(2)` of C from the top whose d node is not between fixed
    ///    geometries: each point X of the members from the head with no flag that is concentric with C
    ///    (`DCM2_geometries_concentric(C, X, L, A)`) gets the flag.
    /// 3. A non-rigid set (slot 111, the types 7 thru 9) flags its centre g node (`centre_gnode`, 0x732ca0) and the
    ///    identicals of the centre (`set_flag_on_identicals`, 0x5efc50).
    fn flag_useful_points_in_set(&self, set: Id<GNode>) -> HashSet<Id<GNode>> {
        let mut flag = HashSet::new();
        for l in self.set_members(set) {
            if self.geometry(l).kind != GeometryKind::LINE {
                continue;
            }
            for h in self.kind_bonds_from_top(l, ConstraintKind::COINCIDENT) {
                let p = self.other_node(h);
                if self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED != 0
                    || self.geometry(p).kind != GeometryKind::POINT
                {
                    continue;
                }
                for k in self.kind_bonds_from_top(p, ConstraintKind::COINCIDENT) {
                    let k = self.other_node(k);
                    if self.geometry(k).kind != GeometryKind::LINE {
                        continue;
                    }
                    let class = self.g_nodes[k].identity_class;
                    if (class > 0 && class == self.g_nodes[l].identity_class) || self.my_set(k) != Some(set) {
                        continue;
                    }
                    for x in self.set_members(set) {
                        if flag.contains(&x) || self.geometry(x).kind != GeometryKind::POINT {
                            continue;
                        }
                        let point = self.bond_geometry(x);
                        if self.passive_coincident(&self.bond_geometry(l), &point)
                            && self.passive_coincident(&self.bond_geometry(k), &point)
                        {
                            flag.insert(x);
                        }
                    }
                }
            }
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        for c in self.set_members(set) {
            if !matches!(self.geometry(c).kind.0, 2 | 12) {
                continue;
            }
            for h in self.kind_bonds_from_top(c, ConstraintKind::CONCENTRIC) {
                if self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED != 0 {
                    continue;
                }
                for x in self.set_members(set) {
                    if flag.contains(&x) || self.geometry(x).kind != GeometryKind::POINT {
                        continue;
                    }
                    if geometries_concentric(&self.bond_geometry(c), &self.bond_geometry(x), linear, &view) {
                        flag.insert(x);
                    }
                }
            }
        }
        if self.app_set_data(set).kind != super::set_node::SetKind::Rigid
            && let Some(centre) = self.centre_g_node(set)
        {
            self.ctf_set_flag_on_identicals(centre, None, false, &mut flag);
        }
        flag
    }

    /// `stack_passive_in_set(F1, F2, F3, stack)` (0x79b750): the stack of the passive members of `set`, in the push
    /// sequence (the top is the last item). O(m·b) in the members and their bonds.
    ///
    /// The walk goes from the tail of the member list (+24 of the head) to the head. A member goes onto the stack if
    /// it is a point or a line (the type 0 or 1), no flag holds it, it is not fixed or frozen (+140 ≤ 1) in a set
    /// that is not fixed (+140 is not 0), it is not dragged directly (`being_dragged_directly(false)`), it has no bit
    /// 0x20 in +488, its resolving bias kind is 1 (`resolving_bias`, 0x5f7bb0), and it is passive in the set
    /// ([`Self::passive_in_set`]).
    fn stack_passive_in_set(&self, set: Id<GNode>, flags: [&HashSet<Id<GNode>>; 3]) -> Vec<Id<GNode>> {
        let set_not_fixed = self.g_nodes[set].fixed != FixedState::FIXED;
        let mut members = self.set_members(set);
        members.reverse();
        members
            .into_iter()
            .filter(|&g| {
                let node = &self.g_nodes[g];
                u32::try_from(self.geometry(g).kind.0).is_ok_and(|t| t <= 1)
                    && flags.iter().all(|f| !f.contains(&g))
                    && !(node.fixed.0 <= 1 && set_not_fixed)
                    && !self.being_dragged_directly(g, false)
                    && node.flags & G_FLAG_20 == 0
                    && self.resolving_bias_kind(g) == 1
                    && self.passive_in_set(set, g)
            })
            .collect()
    }

    /// `DCM2_passive_in_set_repository::is_passive_in_set(g)` (0x79b630): the dormant lists of a g node are null
    /// (0x42a590 and 0x42a5a0), thus the result is `true` if the d node of each active bond of `g` has the bit 1 of
    /// +296 and the other end of the bond is in `set` (`my_set`). O(b) in the active bonds.
    pub(crate) fn passive_in_set(&self, set: Id<GNode>, g: Id<GNode>) -> bool {
        self.active_bonds(g).into_iter().all(|h| {
            self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED != 0
                && self.my_set(self.other_node(h)) == Some(set)
        })
    }

    /// `DCM2_restore_passive_in_set(unknown_list, a1, a2, a3, a4, a5)` (0x79a460, decompiled line 2285 of
    /// `prune_overconstrained`). O(n + m·b) in the nodes, the members, and their bonds.
    ///
    /// The radius class count (`a4`) becomes 1 if it is 0. Then each application set of the unknown list
    /// ([`Self::rule_sets`]) with a repository gets `restore_passive_set_members(a1, a2, a3, a4, a5)`
    /// ([`Self::restore_passive_set_members`]), and loses the repository.
    pub(crate) fn restore_passive_in_set(&mut self, p: Id<Partition>, counts: &mut RestoreCounts, a5: bool) {
        if counts.radius_classes == 0 {
            counts.radius_classes = 1;
        }
        for set in self.rule_sets(p) {
            self.restore_passive_set_members_of(set, Some(counts), a5);
        }
    }

    /// `DCM2_set_g_node::restore_passive_set_members(a1, a2, a3, a4, a5)` (0x960b90): with a repository (+656),
    /// [`Self::restore_passive_set_members`], then the repository is deleted. The set erase (0x961d90) and
    /// `restore_set_members` (0x95d290) call it with no counts. O(m·b) in the members and their bonds.
    pub(crate) fn restore_passive_set_members_of(
        &mut self,
        set: Id<GNode>,
        counts: Option<&mut RestoreCounts>,
        a5: bool,
    ) {
        let Some(repository) = self.g_nodes[set].app_set.as_mut().and_then(|data| data.passive.take()) else {
            return;
        };
        self.restore_passive_set_members(set, *repository, counts, a5);
    }

    /// `DCM2_passive_in_set_repository::restore_passive_set_members(a1, a2, a3, a4, a5)` (0x79c270) of the
    /// repository `repository` of `set`. O(m·b) in the members and their bonds.
    ///
    /// S is the stack of the members of the set at the entry, from the head (thus the tail is the top), and R a new
    /// flag.
    ///
    /// 1. Each stored member M from the top of +1088, with its position B from the top of +2144: if B is not null and
    ///    is not in the member list, B becomes the head of the member list. The bit 0x8000 goes off, and slot 20
    ///    (`move_to_list`) puts M before B in the member list, or at its head for a null B. `DCM2_g_node::add_set`
    ///    (0x5e7320). Each bond of the bond stack of M from its top, then its pair, gets `DCM2_h_node::activate`
    ///    (0x61dbf0). If the transform of the set (`DCM2_geometry::transform`, 0x5b4480) is the identity to A and L
    ///    (`am_i_identity(L, A, E, Lg, false)`, 0xb1a010), slot 27 of the geometry of M (`reset_transform(false)`).
    ///    M gets R.
    /// 2. Each member X of S from the top: for each of the first c bonds of X (c the active count, read again after
    ///    each call) whose d node is an identity between fixed geometries (bits 0 and 1 of +296) and whose other end
    ///    O has R, `prune_identity_class(O, class of X, true, d)` (0x48d470). Then the same walk with the d nodes
    ///    between fixed geometries that are an identity or have the bit 1 of the property bits (+284): if the
    ///    concentric class of X (+152) is not 0, `partition_concentrics(O, class, true, d)` (0x48de50). Then the same
    ///    walk with the d nodes between fixed geometries that are an identity or have the type 4 or 5: if the parallel
    ///    class of X (+148) is not 0, `partition_parallels(O, class, &n, true, d)` (0x48fd70).
    /// 3. With the counts: each member with R from the head gets `a1 = partition_identities(M, a1, true)` (0x48d7e0).
    ///    Then each member with R from the head that has an active bond, is fixed (+140 is 0), or `a5` gets
    ///    `a2 = partition_geometry(M, a2, &a4, &n, true, false)` (0x493ac0), and `a3 += n`.
    fn restore_passive_set_members(
        &mut self,
        set: Id<GNode>,
        mut repository: PassiveRepository,
        counts: Option<&mut RestoreCounts>,
        a5: bool,
    ) {
        let set_list = self.set_members_list(set);
        let stayed = self.set_members(set);
        let mut restored: HashSet<Id<GNode>> = HashSet::new();
        let mut position = None;
        while let Some(m) = repository.members.pop() {
            if let Some(b) = repository.positions.pop() {
                position = b;
            }
            if let Some(b) = position
                && self.g_nodes[b].links.list_field() != Some(set_list)
            {
                position = self.g_lists[set_list].head();
            }
            self.g_nodes[m].flags &= !G_PASSIVE_IN_SET;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, m, Some(set_list), position);
            self.add_original_set(m, set);
            if let Some(Some(bonds)) = repository.bonds.pop() {
                for &h in bonds.iter().rev() {
                    self.activate_bond(h);
                    let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
                    self.activate_bond(pair);
                }
            }
            let view = self.bond_globals().view;
            let r = self.globals.resolutions;
            let t = self.geometry(set).slots.read(view.state, view.angular, view.epsilon);
            if t.am_i_identity(r.angular, r.linear) {
                self.reset_transform(m, false);
            }
            restored.insert(m);
        }
        self.set_lists.remove(&repository.list);
        self.g_lists.remove(repository.list);
        for &x in stayed.iter().rev() {
            self.restore_classes_from(x, &restored);
        }
        let Some(counts) = counts else {
            return;
        };
        let members = self.set_members(set);
        for &m in &members {
            if restored.contains(&m) {
                counts.identities = self.partition_identities(m, counts.identities, true);
            }
        }
        for &m in &members {
            let node = &self.g_nodes[m];
            if restored.contains(&m) && (node.bond_counts.0[0] != 0 || node.fixed == FixedState::FIXED || a5) {
                let mut n = 0;
                counts.classes =
                    self.partition_geometry(m, counts.classes, &mut counts.radius_classes, &mut n, true, false);
                counts.sum += n;
            }
        }
    }

    /// The three walks of the step 2 of [`Self::restore_passive_set_members`] over the active bonds of the member `x`
    /// that stayed in the set. Each walk follows the next pointers (+16) from the head and reads the active count (+16
    /// of the list) again after each call. O(b) in the bonds, plus the calls.
    fn restore_classes_from(&mut self, x: Id<GNode>, restored: &HashSet<Id<GNode>>) {
        for walk in 0..3 {
            let list = self.g_nodes[x].bonds;
            let mut h = self.bond_lists[list].head();
            let mut i = 0;
            while i < self.g_nodes[x].bond_counts.0[0] {
                let Some(bond) = h else { break };
                let d = self.bonds[bond].d_node;
                let node = &self.d_nodes[d];
                let between = node.flags & D_BETWEEN_FIXED != 0;
                let identity = node.flags & D_IDENTITY != 0;
                let other = self.other_node(bond);
                if restored.contains(&other) {
                    match walk {
                        0 if between && identity => {
                            let class = self.g_nodes[x].identity_class;
                            self.prune_identity_class(other, class, true, Some(d));
                        }
                        1 if between && (identity || node.properties & 2 != 0) => {
                            let class = self.g_nodes[x].classes[1];
                            if class != 0 {
                                self.partition_concentrics(other, class, true, Some(d));
                            }
                        }
                        2 if between && (identity || matches!(node.kind.0, 4 | 5)) => {
                            let class = self.g_nodes[x].classes[0];
                            if class != 0 {
                                let mut perpendicular = 0;
                                self.partition_parallels(other, class, &mut perpendicular, true, Some(d));
                            }
                        }
                        _ => {}
                    }
                }
                h = self.bonds[bond].links.next();
                i += 1;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, GType};

    use super::G_PASSIVE_IN_SET;
    use crate::model::arena::Id;
    use crate::model::kinds::GeometryKind;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// A scalable set (app 1) with the points 2 and 3 as members, and the point 4 out of the set. With `bond`, the
    /// DISTANCE 10 joins the points 2 and 4. Return the system, the main partition, the set, and the points 2 and 3.
    fn scalable_set(bond: bool) -> (System<TestApp>, Id<Partition>, Id<GNode>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::ScalableSet));
        for (a, x) in [(2, 0.0), (3, 1.0), (4, 5.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        app.dimensions.insert(10, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let points = [2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        if bond {
            s.add_d(AppPtr::from_addr(10), points[0], points[2])
                .expect("a dimension");
        }
        s.add_to_set(points[0], set);
        s.add_to_set(points[1], set);
        let main = s.main;
        s.partitions[main].global_data.count_geometry(GeometryKind(7));
        (s, main, set, [points[0], points[1]])
    }

    #[test]
    fn a_member_with_a_bond_out_of_the_set_is_not_passive() {
        let (s, _, set, [p2, p3]) = scalable_set(true);
        assert!(!s.passive_in_set(set, p2));
        assert!(s.passive_in_set(set, p3));
        let none = std::collections::HashSet::new();
        assert_eq!(s.stack_passive_in_set(set, [&none, &none, &none]), vec![p3]);
    }

    #[test]
    fn a_fixed_member_of_a_free_set_is_not_stacked() {
        let (mut s, _, set, [p2, p3]) = scalable_set(true);
        s.g_nodes[p3].fixed = crate::system::nodes::FixedState::FIXED;
        let none = std::collections::HashSet::new();
        assert!(s.stack_passive_in_set(set, [&none, &none, &none]).is_empty());
        assert!(!s.passive_in_set(set, p2));
    }

    #[test]
    fn the_store_takes_the_passive_member_out_and_the_restore_puts_it_back() {
        let (mut s, main, set, [p2, p3]) = scalable_set(true);
        let before = s.set_members(set);
        assert!(s.move_passive_in_set(main));
        assert_eq!(s.set_members(set), [p2]);
        assert_eq!(s.my_set(p3), Some(set), "the list of the repository belongs to the set");
        assert_ne!(s.g_nodes[p3].flags & G_PASSIVE_IN_SET, 0);
        assert!(!s.app_set_data(set).app_members.contains(&p3));
        let mut counts = super::RestoreCounts::default();
        s.restore_passive_in_set(main, &mut counts, false);
        assert_eq!(s.set_members(set), before);
        assert_eq!(s.g_nodes[p3].flags & G_PASSIVE_IN_SET, 0);
        assert!(s.app_set_data(set).app_members.contains(&p3));
        assert_eq!(counts.radius_classes, 1, "the count 0 becomes 1");
        assert!(s.app_set_data(set).passive.is_none());
    }

    #[test]
    fn a_set_with_no_passive_member_keeps_no_repository() {
        let (mut s, main, set, [p2, p3]) = scalable_set(true);
        s.g_nodes[p3].fixed = crate::system::nodes::FixedState::FIXED;
        assert!(!s.move_passive_in_set(main));
        assert_eq!(s.set_members(set).len(), 2);
        assert!(s.set_members(set).contains(&p2));
        assert!(s.app_set_data(set).passive.is_none());
    }
}
