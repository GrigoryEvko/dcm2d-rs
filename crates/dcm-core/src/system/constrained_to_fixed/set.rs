//! The analysis of a set in step 2 of `DCM2_prune_constrained_to_fixed`: `analyse_set` (0x4f8540), with
//! `analyse_fixed_in_set` (0x4d59b0) and `analyse_set_bond` (0x4e5ce0).
//!
//! A set is one rigid body: its members move together. The analysis finds the components of the set that the fixed
//! members give (`analyse_fixed_in_set`), then the components that the bonds of the free members to the fixed
//! geometries give (`analyse_set_bond`). The integer +48 of the set holds its components: 4 the direction, 0x40 the
//! position, 68 both, and 1 all. A set with all its components fixed gives each member the component 1.

use std::collections::HashSet;

use super::equivalences::RIGID_DIMENSIONS;
use super::node::BondResult;
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::numeric::cache::a_dimension;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::resolve::angular_freedoms;
use crate::system::rigid_freedoms::{RigidFreedoms, rigid_type};
use crate::system::set_node::SetKind;
use dcm_frustum::app::Application;

/// Bit 1 of the flag word +296 of a d node: a d node that the analysis skips
const D_SKIP: u32 = 2;
/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;

/// The components of a set in the integer +48
mod set_comp {
    /// The direction of the set
    pub const DIRECTION: i32 = 4;
    /// The position of the set
    pub const POSITION: i32 = 0x40;
}

/// The bond stacks of `analyse_set` (the four stacks of `DCM2_ctf_bond_stacks` and the bond stack of the original).
/// A stack of the original is a `Vec` with its top at the end.
#[derive(Default, Debug)]
pub(super) struct SetStacks {
    /// The bonds of the result 6 (`solve_set_simultaneous_case`, the stack at +0 of `DCM2_ctf_bond_stacks`)
    pub(super) simultaneous: Vec<Id<Bond>>,
    /// The d nodes of the result 2: `prune_with_t_nodes` (+1056)
    pub(super) prune: Vec<Id<DNode>>,
    /// The d nodes of the result 3: slot 268 (`prune_angle_component`, +2112)
    pub(super) angle: Vec<Id<DNode>>,
    /// The d nodes of the result 4: slot 267 (`prune_centre_component`, +3168)
    centre: Vec<Id<DNode>>,
}

impl SetStacks {
    /// Push the d node of a result 2, 3, or 4 onto its stack. O(1).
    fn push_prune(&mut self, result: BondResult, d: Id<DNode>) {
        match result {
            BondResult::Prune => self.prune.push(d),
            BondResult::AngleComponent => self.angle.push(d),
            BondResult::CentreComponent => self.centre.push(d),
            _ => {}
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_constrained_to_fixed::analyse_set(set, solved, used)` (0x4f8540) in the analysis `ctf`. O(m · b²) for m
    /// members with b bonds.
    ///
    /// 1. A set with all its components fixed, and a scalable set (the types 7 thru 9) with the manager globals byte
    ///    +19 ("use best code"), returns at once. With no set in the analysis (+56 and +64 are null, thus
    ///    `in_set_analysis` is `false`) and a fixed member (slot 87, `contains_fixed`): `analyse_fixed_in_set`
    ///    ([`Self::ctf_analyse_fixed_in_set`]) for a rigid set, and `analyse_fixed_in_non_rigid_set` (0x4d5ce0) for a
    ///    scalable set (slot 111).
    /// 2. L0 is the count of the member lines with a component of 0x41 and of 5 ([`Self::ctf_set_fixed_lines`]).
    /// 3. Each free member (+140 is not 0), from the head of the member list: each of its active bonds, from the head,
    ///    whose d node is not a dimension (or is rigid, with the manager globals byte +235), has no bit 1 of +296, and
    ///    is not all used: `analyse_set_bond`. The result 1 pushes the d node onto `used`, 2, 3, and 4 push it onto
    ///    their prune stacks, 5 writes 0 into the integer +48 of the set and of its members and stops, and 6 pushes
    ///    the bond onto the bond stack S if the member does not have all its components fixed.
    /// 4. The bonds of S, in their push sequence, go to `analyse_set_bond` again: 2, 3, 4, and 5 act as in step 3, 6
    ///    pushes the bond onto S again, and 1 does nothing.
    /// 5. `solve_set_simultaneous_case(set, used, S)` ([`Self::ctf_solve_set_simultaneous_case`], with the set of the
    ///    analysis `analysis`) for a rigid set, and `solve_scalable_set_simultaneous_case(set,
    ///    used, S)` ([`Self::ctf_solve_scalable_set_simultaneous_case`]) for a scalable set. The result −1 stops.
    /// 6. Each d node of the prune stack, from the top, that is not passive: `prune_with_t_nodes(3, PRUNED)` (the byte
    ///    +2272 of the analysis is 1). Each d node of the angle stack: slot 268 (`prune_angle_component`). Each d node of
    ///    the centre stack: slot 267 (`prune_centre_component`).
    /// 7. A set that does not have all its components fixed: if it has the direction or all the components (the
    ///    components 5), and more member lines than L0 have the components, then the other node of each active bond
    ///    of each such line (`store_all_active`, from the top) whose d node is not a dimension goes onto `solved` if it
    ///    does not have all its components fixed (the graph node: the set of a member).
    /// 8. A set with all its components fixed: each member gets the component 1, then `solve_equivalences(members,
    ///    true)`. The other node of each active bond of each member, as in step 7, goes onto `solved`. Then
    ///    `analyse_symmetry_ladders(member, used)` for each member.
    ///
    /// # Panics
    ///
    /// For a scalable set with a fixed member (`analyse_fixed_in_non_rigid_set`), for the paths of [`Self::ctf_analyse_set_bond`], [`Self::ctf_solve_set_simultaneous_case`], and
    /// [`Self::ctf_solve_scalable_set_simultaneous_case`] that the port does not have, and for a star node at the
    /// other end of a bond of a member: task K.3.
    pub(super) fn ctf_analyse_set(
        &mut self,
        set: Id<GNode>,
        ctf: &super::Ctf,
        solved: &mut Vec<Id<GNode>>,
        used: &mut Vec<Id<DNode>>,
    ) {
        let analysis = ctf.set;
        let in_set_analysis = analysis.is_some();
        let kind = self.app_set_data(set).kind;
        if (self.globals.use_best_code && kind != SetKind::Rigid) || self.ctf_all_components_fixed(set) {
            return;
        }
        if !in_set_analysis && ctf.node.is_none() && self.app_set_data(set).fixed_members > 0 {
            if kind == SetKind::Rigid {
                self.ctf_analyse_fixed_in_set(set);
            } else {
                not_ported(
                    "analyse_fixed_in_non_rigid_set of a scalable set with a fixed member",
                    0x4d_5ce0,
                );
            }
        }
        let lines0 = self.ctf_set_fixed_lines(set);
        let p = self.partition_of(set);
        let use_t_nodes = self.use_t_nodes(p);
        let mut stacks = SetStacks::default();
        for m in self.set_members(set) {
            if self.g_nodes[m].fixed == FixedState::FIXED {
                continue;
            }
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                if (a_dimension(node.kind) && !(RIGID_DIMENSIONS && node.rigid)) || node.flags & D_SKIP != 0 {
                    continue;
                }
                // With `use_t_nodes`, slot 147 of the d node (`between_rigid(false)`, 0x4f8802) skips the bond.
                if use_t_nodes && self.foa_between_rigid(d) {
                    continue;
                }
                if self.ctf_is_all_used(d) {
                    continue;
                }
                match self.ctf_analyse_set_bond(h, set) {
                    BondResult::Solved => used.push(d),
                    BondResult::Inconsistent => {
                        self.ctf_set_inconsistent(set);
                        return;
                    }
                    BondResult::Simultaneous => {
                        if !self.ctf_all_components_fixed(m) {
                            stacks.simultaneous.push(h);
                        }
                    }
                    result => stacks.push_prune(result, d),
                }
            }
        }
        if !stacks.simultaneous.is_empty() {
            for h in std::mem::take(&mut stacks.simultaneous) {
                let d = self.bonds[h].d_node;
                match self.ctf_analyse_set_bond(h, set) {
                    BondResult::Inconsistent => {
                        self.ctf_set_inconsistent(set);
                        return;
                    }
                    BondResult::Simultaneous => stacks.simultaneous.push(h),
                    result => stacks.push_prune(result, d),
                }
            }
        }
        let result = if kind == SetKind::Rigid {
            self.ctf_solve_set_simultaneous_case(set, analysis, used, &mut stacks)
        } else {
            self.ctf_solve_scalable_set_simultaneous_case(set, in_set_analysis, &stacks)
        };
        if result == super::node::SIMULTANEOUS_STOP {
            return;
        }
        while let Some(d) = stacks.prune.pop() {
            if !self.ctf_d_passive(d) {
                self.prune_with_t_nodes(d, crate::model::status::NodeStatus::Pruned);
            }
        }
        if !stacks.angle.is_empty() || !stacks.centre.is_empty() {
            not_ported(
                "prune_angle_component and prune_centre_component of a rigid star d node in analyse_set",
                0x4f_8c6a,
            );
        }
        if !self.ctf_all_components_fixed(set) {
            if self.g_nodes[set].number & 5 != 0 && lines0 < self.ctf_set_fixed_lines(set) {
                for m in self.set_members(set) {
                    if self.geometry(m).kind == GeometryKind::LINE {
                        let number = self.g_nodes[m].number;
                        if number & 0x41 != 0 && number & 5 != 0 {
                            self.ctf_push_unfixed_partners(m, solved);
                        }
                    }
                }
            }
            return;
        }
        let members = self.set_members(set);
        for &m in &members {
            self.ctf_set_int(m, 1);
        }
        let list = self.set_members_list(set);
        self.ctf_solve_equivalences(list, true);
        for &m in &members {
            self.ctf_push_unfixed_partners(m, solved);
        }
        for &m in &members {
            self.ctf_analyse_symmetry_ladders(m, used);
        }
    }

    /// The result 5 of `analyse_set_bond` in `analyse_set`: the integer +48 of the set and of each member becomes 0.
    /// O(m).
    fn ctf_set_inconsistent(&mut self, set: Id<GNode>) {
        self.g_nodes[set].number = 0;
        for m in self.set_members(set) {
            self.g_nodes[m].number = 0;
        }
    }

    /// Slot 106 of a d node (`DCM2_d_node::passive`, 0x281430): `true` if its two bonds are passive. O(1).
    pub(super) fn ctf_d_passive(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        self.bonds[h1].passive && self.bonds[h2].passive
    }

    /// The count of the member lines (the type 1) whose integer +48 has a component of 0x41 and a component of 5.
    /// O(m).
    fn ctf_set_fixed_lines(&self, set: Id<GNode>) -> usize {
        self.set_members(set)
            .into_iter()
            .filter(|&m| {
                let number = self.g_nodes[m].number;
                self.geometry(m).kind == GeometryKind::LINE && number & 0x41 != 0 && number & 5 != 0
            })
            .count()
    }

    /// The walk of the bonds of a member at the end of `analyse_set` (0x4f8e10 and 0x4f9300): each active bond of `m`
    /// (`store_all_active(stack, null)`), from the top, whose d node is not a dimension (`a_dimension`): the graph node
    /// of the other end (`DCM2_h_node::graph_node`, the set of a member) goes onto `solved` if it does not have all its
    /// components fixed. O(b) in the bonds of the identicals.
    ///
    /// A star node S at the other end (slot 130, `star_node`) gives two nodes in its place, each with the same test:
    /// for the third star d node of S (+544), `star_orig_gact` and `star_orig_goth` (slots 282 and 283, the ends
    /// `gact_node` and `goth_node` of S). For each other star d node, the graph node of `DCM2_h_node::star_partner`
    /// (the partner of `m` in S) and the graph node of `star_third_node` (slot 281).
    ///
    /// # Panics
    ///
    /// If the end of a star d node that is not the third has no partner in the star.
    fn ctf_push_unfixed_partners(&self, m: Id<GNode>, solved: &mut Vec<Id<GNode>>) {
        let mut bonds = Vec::new();
        self.store_active_bonds(m, None, &mut bonds);
        for &h in bonds.iter().rev() {
            if a_dimension(self.d_nodes[self.bonds[h].d_node].kind) {
                continue;
            }
            let other = self.other_node(h);
            let other = self.my_set(other).unwrap_or(other);
            let Some(data) = self.g_nodes[other].star.as_ref() else {
                if !self.ctf_all_components_fixed(other) {
                    solved.push(other);
                }
                continue;
            };
            let d = self.bonds[h].d_node;
            let pair = if data.d_nodes[2] == Some(d) {
                (self.gact_node(other), self.goth_node(other))
            } else {
                let partner = self
                    .star_partner_of(other, self.bonds[h].g_node)
                    .expect("the end of a star d node has its partner (DCM2_h_node::star_partner)");
                (self.graph_node(partner), self.graph_node(self.star_third_node(other)))
            };
            for g in [pair.0, pair.1] {
                if !self.ctf_all_components_fixed(g) {
                    solved.push(g);
                }
            }
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_fixed_in_set(set)` (0x4d59b0): the components of the set that its fixed
    /// members give. O(m) in the members.
    ///
    /// 1. Each member with all its components fixed, from the head of the member list, goes into a
    ///    `DCM2_rigid_freedoms` ([`Self::rigid_freedoms_add`]). A full rigid body stops the walk.
    /// 2. The kind of the freedoms gives the components of the set: a direction or a line (1 and 3) gives 4, a
    ///    position (2) gives 0x40, and a full body (4) gives 1. With nothing (0), the function returns.
    /// 3. Each free member (+140 is not 0): for a position, a point, a circle, an ellipse, or a fixed radius circle
    ///    (the types 0, 2, 3, and 12) whose position (slot 169, `value(true)`) is nearer to the position of the
    ///    freedoms than the linear resolution (`comisd` with `jbe`, thus a NaN gives nothing) gets the component 2.
    ///    For a full body, each free member gets the component 1. For a direction, a member with angular freedoms
    ///    (slot 83) gets the component 4.
    pub(super) fn ctf_analyse_fixed_in_set(&mut self, set: Id<GNode>) {
        let mut rf = RigidFreedoms::new();
        let members = self.set_members(set);
        let mut full = false;
        for &m in &members {
            if self.ctf_all_components_fixed(m) && self.rigid_freedoms_add(&mut rf, m) && rf.kind == rigid_type::FULL {
                full = true;
                break;
            }
        }
        let kind = if full { rigid_type::FULL } else { rf.kind };
        match kind {
            rigid_type::NONE => return,
            rigid_type::DIRECTION | rigid_type::LINE => {
                self.ctf_set_int(set, self.g_nodes[set].number | set_comp::DIRECTION);
            }
            rigid_type::POSITION => self.ctf_set_int(set, self.g_nodes[set].number | set_comp::POSITION),
            rigid_type::FULL => self.ctf_set_int(set, 1),
            _ => {}
        }
        let view = self.bond_globals().view;
        let linear = self.globals.linear_accuracy;
        for &m in &members {
            if self.g_nodes[m].fixed == FixedState::FIXED {
                continue;
            }
            match kind {
                rigid_type::POSITION => {
                    if matches!(self.geometry(m).kind.0, 0 | 2 | 3 | 12) {
                        let value = self.bond_geometry(m).value(&view);
                        if !crate::branch::jbe(linear, (rf.position - value).length()) {
                            self.ctf_set_int(m, self.g_nodes[m].number | 2);
                        }
                    }
                }
                rigid_type::FULL => self.ctf_set_int(m, 1),
                rigid_type::DIRECTION => {
                    if angular_freedoms(self.geometry(m).kind) > 0 {
                        self.ctf_set_int(m, self.g_nodes[m].number | 4);
                    }
                }
                _ => {}
            }
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_set_bond(h, set)` (0x4e5ce0): the analysis of the bond `h` of a member M
    /// of the set to the other node O. The switch compares the d node type as an unsigned value with 71. A component
    /// of 5 is the direction or all, and of 3 the centre or all. O(1), plus the analyses.
    ///
    /// - DISTANCE: with the manager globals byte +235, a rigid d node, and O fixed: R(set). Else 0.
    /// - ANGLE: with the byte, a rigid d node, and O with a component of 5: R5(set). Else 0.
    /// - CONCENTRIC: 0 for a fixed M, for M with a component of 3, or for O with none. Else with a concentric path
    ///   from O to the set (`find_concentric_path`): the satisfied result for a fixed set (2, or 5 if not satisfied).
    /// - PARALLEL and PERPENDICULAR: 0 if the set has a component of 5 or O has none.
    /// - COINCIDENT with an identity: [`Self::ctf_analyse_set_identity`].
    /// - COINCIDENT with no identity, and TANGENT: 0 if O is not fixed, else R(set). A COINCIDENT whose O has a
    ///   component of 5 but none of 0x41 gives 6.
    /// - The type 41 (`AXIS_SYMMETRY` star d node): R(set) if its two original nodes (slots 282 and 283) are fixed,
    ///   else 0.
    ///
    /// R(set) is the satisfied result (2, or 5 if `satisfied_with_parameter_constraints` is `false`) for a fixed set,
    /// else 6. R5 tests the components 5 of the set in place of all the components.
    ///
    /// # Panics
    ///
    /// For the moves of a free set (a CONCENTRIC, a PARALLEL, or a PERPENDICULAR that solves a component: the
    /// transform of the set, `transforming_set`, and `fixed_set_centre`), `find_concentric_path`, and
    /// `analyse_set_symmetry`: task K.3.
    fn ctf_analyse_set_bond(&mut self, h: Id<Bond>, set: Id<GNode>) -> BondResult {
        let d = self.bonds[h].d_node;
        let m = self.bonds[h].g_node;
        let o = self.other_node(h);
        let node = &self.d_nodes[d];
        let rigid = RIGID_DIMENSIONS && node.rigid;
        let (identity, kind) = (node.flags & D_IDENTITY != 0, node.kind.0);
        let (mn, on, sn) = (self.g_nodes[m].number, self.g_nodes[o].number, self.g_nodes[set].number);
        let fixed_or_simultaneous = |s: &Self, fixed: bool| {
            if fixed {
                s.ctf_satisfied_set_result(d)
            } else {
                BondResult::Simultaneous
            }
        };
        match u32::try_from(kind).unwrap_or(u32::MAX) {
            0 if rigid && self.ctf_all_components_fixed(o) => {
                fixed_or_simultaneous(self, self.ctf_all_components_fixed(set))
            }
            1 if rigid && on & 5 != 0 => fixed_or_simultaneous(self, sn & 5 != 0),
            2 => {
                if self.g_nodes[m].fixed == FixedState::FIXED || mn & 3 != 0 || on & 3 == 0 {
                    return BondResult::Nothing;
                }
                not_ported("find_concentric_path of a CONCENTRIC in analyse_set_bond", 0x4e_5f0d)
            }
            4 | 5 => {
                if sn & 5 == 0 && on & 5 != 0 {
                    not_ported(
                        "the PARALLEL or PERPENDICULAR move of a set in analyse_set_bond",
                        0x4e_5e2f,
                    );
                }
                BondResult::Nothing
            }
            6 if identity => self.ctf_analyse_set_identity(m, h, o, set),
            6 if on & 5 != 0 && on & 0x41 == 0 => BondResult::Simultaneous,
            6 | 7 => {
                if !self.ctf_all_components_fixed(o) {
                    return BondResult::Nothing;
                }
                fixed_or_simultaneous(self, self.ctf_all_components_fixed(set))
            }
            40 => not_ported("analyse_set_symmetry", 0x4e_56e0),
            41 => not_ported("the AXIS_SYMMETRY star d node in analyse_set_bond", 0x4e_5ffd),
            71 => self.ctf_analyse_set_t_value(m, h),
            _ => BondResult::Nothing,
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_set_t_value(set, h)` (0x4d8760) of the bond `h` of the member `m` to a t
    /// star d node (the type 71). O(p²) in the degree of a spline for the satisfied test.
    ///
    /// If the other two nodes of the star d node of `h` (`DCM2_star_d_node::other_two_nodes`) and the g node of `h`
    /// have all their components fixed (`all_components_fixed`, 0x4d0a40), `DCM2_t_star::satisfied(0x40000)`
    /// (0xb2d7f0, [`Self::t_star_satisfied`]) of the star gives 2, else 5. Each other case gives 0: the original
    /// returns r8d, which it zeroes before the first call of `all_components_fixed` and which that function does not
    /// write (0x4d87ad).
    ///
    /// Measured with `gdb` in the feat session of the seed 1: 28 calls.
    fn ctf_analyse_set_t_value(&self, m: Id<GNode>, h: Id<Bond>) -> BondResult {
        let d = self.bonds[h].d_node;
        let (a, b) = self.star_other_two_nodes(d);
        if !self.ctf_all_components_fixed(a) || !self.ctf_all_components_fixed(b) || !self.ctf_all_components_fixed(m) {
            return BondResult::Nothing;
        }
        if self.t_star_satisfied(d) {
            BondResult::Prune
        } else {
            BondResult::Inconsistent
        }
    }

    /// `DCM2_constrained_to_fixed::analyse_set_identity(m, h, o, set)` (0x4d6660): the identity COINCIDENT `h` of the
    /// member `m` to the node `o`. O(m + b) in the members and the identity path.
    ///
    /// 1. 0 if the first end of the d node is a parametric curve (the types 4 thru 6) and one of the two ends is a
    ///    regenerated parametric, or if `o` does not have all its components fixed.
    /// 2. The satisfied result (2, or 5) if the set or `m` has all its components fixed.
    /// 3. 6 if the set has a component of 0x41 or none of 5, and also if `m` is not a point.
    /// 4. Else the set moves with the point onto `o`: `DCM2_t_make_identical(m, o)` gives T, `transforming_set`
    ///    ([`Self::ctf_transforming_set`]), and slot 236 of the set (`transform_geometry(T, false)`,
    ///    0x963590) moves each member and then the set. The set gets the component 0x40 and `m` the component 1. Then
    ///    [`Self::ctf_set_fixedness_from_point`], the used mark of the d node, and the used mark of each d node of the
    ///    identity path from `m` to a fixed node (`DCM2_g_node_util::identity_path_to_fixed`, 0x604e60). The result
    ///    is 1.
    fn ctf_analyse_set_identity(&mut self, m: Id<GNode>, h: Id<Bond>, o: Id<GNode>, set: Id<GNode>) -> BondResult {
        let d = self.bonds[h].d_node;
        let first = self.d_nodes[d].bonds[0];
        let a = self.bonds[first].g_node;
        let b = self.other_node(first);
        let regenerated = (4..=6).contains(&self.geometry(a).kind.0)
            && (self.a_regenerated_parametric(a, false) || self.a_regenerated_parametric(b, false));
        if regenerated || !self.ctf_all_components_fixed(o) {
            return BondResult::Nothing;
        }
        if self.ctf_all_components_fixed(set) || self.ctf_all_components_fixed(m) {
            return self.ctf_satisfied_set_result(d);
        }
        let number = self.g_nodes[set].number;
        if number & 0x41 != 0 || number & 5 == 0 || self.geometry(m).kind != GeometryKind::POINT {
            return BondResult::Simultaneous;
        }
        let target = self.bond_geometry(o);
        let t = self.t_make_identical_to(m, &target);
        self.ctf_transforming_set(set);
        self.ctf_set_transform_geometry(set, &t);
        self.ctf_set_int(set, self.g_nodes[set].number | set_comp::POSITION);
        self.ctf_set_int(m, self.g_nodes[m].number | 1);
        self.ctf_set_fixedness_from_point(m, set);
        self.ctf_mark_used(d);
        let mut path = Vec::new();
        if self.ctf_path_to_fixed(m, &mut HashSet::new(), &mut path) {
            for &e in path.iter().rev() {
                self.ctf_mark_used(e);
            }
        }
        BondResult::Solved
    }

    /// Slot 236 of a rigid set (`DCM2_set_g_node::transform_geometry(T, false)`, 0x963590): slot 236 of each member,
    /// from the head of the member list, then `DCM2_g_node::transform_geometry` of the set
    /// ([`Self::transform_geometry`]). O(m).
    fn ctf_set_transform_geometry(&mut self, set: Id<GNode>, t: &crate::model::transform::Transform2d) {
        self.transform_geometry(set, t);
    }

    /// `DCM2_constrained_to_fixed::set_fixedness_on_set_members_from_point(p, set)` (0x4d63b0): the components that
    /// the fixed point `p` gives to the other members of the set. O(m) in the members.
    ///
    /// The distance compares are `comisd` with `jbe` against the linear resolution L, thus a NaN gives nothing.
    ///
    /// - A line (the reads: its direction, slot 52 `(true, true)`, its base point, slot 51, then the position of `p`):
    ///   if |(p − base) × direction| is less than L, the component 1 for a line with a component of 5, else 0x40.
    /// - A circle, an ellipse, or a fixed radius circle (the reads: the member, then `p`): the component 2 if the
    ///   distance of the positions is less than L.
    /// - A point (the same reads): the component 1 if the distance is less than L.
    fn ctf_set_fixedness_from_point(&mut self, p: Id<GNode>, set: Id<GNode>) {
        let view = self.bond_globals().view;
        let linear = self.globals.linear_accuracy;
        for m in self.set_members(set) {
            if m == p {
                continue;
            }
            let kind = self.geometry(m).kind.0;
            let geometry = self.bond_geometry(m);
            let point = self.bond_geometry(p);
            match kind {
                1 => {
                    let direction = geometry.line_direction(&view, true, true);
                    let base = geometry.line_base_point(&view);
                    let distance = (point.value(&view) - base).cross(direction).abs();
                    if !crate::branch::jbe(linear, distance) {
                        let number = self.g_nodes[m].number;
                        self.ctf_set_int(m, number | if number & 5 != 0 { 1 } else { set_comp::POSITION });
                    }
                }
                0 | 2 | 3 | 12 => {
                    let own = geometry.value(&view);
                    let distance = (point.value(&view) - own).length();
                    if !crate::branch::jbe(linear, distance) {
                        self.ctf_set_int(m, self.g_nodes[m].number | if kind == 0 { 1 } else { 2 });
                    }
                }
                _ => {}
            }
        }
    }

    /// `get_path_to_fixed(g, flag, stack, stack, path)` (0x603360, static) of `identity_path_to_fixed`: `true` for a
    /// fixed `g` (+140 is 0). Else `g` gets the flag, and each active bond of `g`, from the head, whose d node is a
    /// CONCENTRIC or an identity and whose other node has no flag continues the walk at the other node. A walk that
    /// finds a fixed node pushes the d node onto `path` and gives `true`. O(n + b) in the walk.
    fn ctf_path_to_fixed(&self, g: Id<GNode>, flag: &mut HashSet<Id<GNode>>, path: &mut Vec<Id<DNode>>) -> bool {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return true;
        }
        flag.insert(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            let other = self.other_node(h);
            if (node.kind.0 != 2 && node.flags & D_IDENTITY == 0) || flag.contains(&other) {
                continue;
            }
            if self.ctf_path_to_fixed(other, flag, path) {
                path.push(d);
                return true;
            }
        }
        false
    }

    /// The result of `analyse_set_bond` for a d node between fixed geometries (`LABEL_14`): 2 if
    /// `satisfied_with_parameter_constraints(d)`, else 5. O(1).
    fn ctf_satisfied_set_result(&self, d: Id<DNode>) -> BondResult {
        if self.ctf_satisfied_with_parameter_constraints(d) {
            BondResult::Prune
        } else {
            BondResult::Inconsistent
        }
    }

    /// `DCM2_constrained_to_fixed::solve_scalable_set_simultaneous_case(set, used, stacks)` (0x4f7d00) of a scalable
    /// set (the types 7 thru 9). O(1) for the paths of the port.
    ///
    /// The result is 0 with no bond on the simultaneous stack (the count +1040), in a set analysis (+56 is not null),
    /// and with one bond for a set with no component of 0x45. Else the function calls `solve_angle_fixed` (0x4e4c00),
    /// `sort_set_bonds_in_importance` (0x4d2860), `jiggle_scalable_set`, and `compute_scalable_set` (0x4d7780) for
    /// each bond of the stack.
    ///
    /// # Panics
    ///
    /// With two or more bonds on the stack, or one bond and a component of 0x45: task K.3.
    fn ctf_solve_scalable_set_simultaneous_case(
        &mut self,
        set: Id<GNode>,
        in_set_analysis: bool,
        stacks: &SetStacks,
    ) -> i32 {
        let count = stacks.simultaneous.len();
        if count == 0 || in_set_analysis {
            return 0;
        }
        let number = self.g_nodes[set].number;
        if number & 0x45 == 0 && count == 1 {
            return 0;
        }
        not_ported(
            "solve_angle_fixed (0x4e4c00) and compute_scalable_set of solve_scalable_set_simultaneous_case",
            0x4f_7d00,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// The points 1 at (1, 2), 2 at (1, 2), and 3 at (4, 6) in an internal rigid set, with the point 1 fixed (the
    /// components 1 and 2 of the analysis) and the count of the fixed members 1. The result is the system, the set,
    /// and the three points.
    fn set_with_a_fixed_point() -> (System<TestApp>, Id<GNode>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        app.shapes.insert(2, Shape::Point([1.0, 2.0]));
        app.shapes.insert(3, Shape::Point([4.0, 6.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        for &p in &points {
            s.add_to_set(p, set);
        }
        s.fix(points[0]);
        s.g_nodes[points[0]].number = 3;
        s.app_set_data_mut(set).fixed_members = 1;
        s.globals.apply_state = crate::model::view::ApplyState(1);
        (s, set, points)
    }

    #[test]
    fn a_fixed_point_gives_the_position_of_the_set_and_of_a_point_on_it() {
        let (mut s, set, [a, b, c]) = set_with_a_fixed_point();
        s.ctf_analyse_fixed_in_set(set);
        assert_eq!(s.g_nodes[set].number, set_comp::POSITION);
        assert_eq!(s.g_nodes[a].number, 3, "a fixed member does not change");
        assert_eq!(
            s.g_nodes[b].number, 2,
            "the free point on the fixed point gets the centre"
        );
        assert_eq!(s.g_nodes[c].number, 0);
    }

    #[test]
    fn two_fixed_points_give_all_the_components() {
        let (mut s, set, [a, b, c]) = set_with_a_fixed_point();
        s.g_nodes[c].number = 3;
        s.ctf_analyse_fixed_in_set(set);
        assert_eq!(s.g_nodes[set].number, 1);
        assert_eq!((s.g_nodes[a].number, s.g_nodes[b].number), (3, 1));
        assert!(s.ctf_all_components_fixed(set));
    }

    #[test]
    fn an_inconsistent_bond_writes_0_into_the_set_and_its_members() {
        let (mut s, set, points) = set_with_a_fixed_point();
        s.g_nodes[set].number = 0x40;
        s.ctf_set_inconsistent(set);
        assert_eq!(s.g_nodes[set].number, 0);
        assert!(points.iter().all(|&p| s.g_nodes[p].number == 0));
    }
}
