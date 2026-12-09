//! The walk of the two searches of `DCM2_scalable` (0x95b740) and of `DCM2_scale_or_affine` (0x95a4d0):
//! `DCM2_g_node_util::large_all_connected(start, search, stack, false, null)` (0x60cde0) with a `DCM2_scalable_search`
//! or a `DCM2_affine_search` as the data.
//!
//! # The nodes of the walk
//!
//! The walk keeps a stack of nodes and a stack of caller nodes (the `DCM2_ap_node` of each node). It removes the node
//! at the top of the stack and calls slot 36 (`all_connected`) of the node. `collect_nodes` (0x2708e0) pushes the next
//! nodes in the opposite sequence, thus the walk removes the first next node first.
//!
//! - A geometry, a star node, and a variable (`DCM2_variable_g_node`) have the node data walk
//!   `DCM2_g_node_data::all_connected` (0x5df9b0): the bonds (`all_con_hn`, 0x5df770), the radius bonds (`all_con_hr`,
//!   0x5df600), and the cf list (+344). The children, the parent, the computing object, the set, the renormalised
//!   bonds and radii, and the offset list give no next node: the hits of the two searches give 0 for them, or the
//!   port has no such field.
//! - A d node with a variable (+128) gives its variable. A variable of a dimension has the cf node of the dimension in
//!   its cf list, thus the walk goes from the variable to the d node (`next(d_node)`), and `DCM2_d_node::all_connected`
//!   (0x3fe1c0) gives the g nodes of its two bonds with no `d_hit`.
//! - The cf list of a variable also has a cf node for each e node that has the variable as a term. The e node
//!   (`DCM2_e_node::all_connected`, 0x458b10) gets `e_hit` (slot 6) and gives the g node of each term.
//! - An internal distance of an EQUAL_DISTANCE gives its equal size, with its hes node as the caller node.
//!   `DCM2_equal_size::all_connected` (0x269950) gives the two ends of the d node of each hes node that slot 17 of the
//!   search accepts, and then the bonds and the radius bonds of the equal size.
//!
//! # The flags
//!
//! The flag of the data marks a g node, an equal size, and an e node at its first visit. A search of
//! `DCM2_scale_or_affine` has a g hitter of the class `DCM2_invalid_graph_g_hitter` (the byte +89 of the scalable
//! search, +81 of the affine search), thus `abort` (slot 21) gives `true` when the search is not valid. Then a g node
//! and an equal size give nothing and get no flag, but the walk goes on through the d nodes and the e nodes. The local
//! flag of `large_all_connected` keeps the visit list: each node that the walk removes from the stack the first time.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::{CURVE_LENGTH, NOT_GEOMETRY_BITS, SET_TYPE_BITS, Search, SearchKind};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::e_node::{CfOwner, EClass, ENode, EType};
use crate::system::nodes::{Bond, DNode, GNode, VNode};

/// A node on the stack of the walk: a `DCM2_s_node`.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum WalkNode {
    /// A g node: a geometry, a star node, a variable, or an equal size
    G(Id<GNode>),
    /// A d node of the cf list of its variable (`next(d_node)`, 0x26d580)
    D(Id<DNode>),
    /// An e node of the cf list of a term
    E(Id<ENode>),
}

/// The caller node (`DCM2_ap_node`) of a node on the stack.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Caller {
    /// The bond of the g node: the other bond of the d node that the walk came through
    Bond(Id<Bond>),
    /// The hes node of an equal size (slot 76 `hes_node` of the internal distance, given as its d node)
    Hes(Id<DNode>),
}

/// The flags of one data object of the walks: the flag of the data on the g nodes (the geometries, the variables,
/// and the equal sizes) and on the e nodes, and the visit list.
#[derive(Debug, Default)]
pub(super) struct WalkFlags {
    /// The g nodes with the flag of the data
    pub(super) g: BTreeSet<Id<GNode>>,
    /// The e nodes with the flag of the data
    e: BTreeSet<Id<ENode>>,
    /// The g nodes of the visit list of each walk (`large_all_connected` pushes it onto its stack a3): each g node the
    /// first time that the walk removes it from its stack, in that sequence
    pub(super) visits: Vec<Vec<Id<GNode>>>,
}

/// The next nodes of one visit, in the sequence of the calls of `next`.
type NextNodes = Vec<(WalkNode, Option<Caller>)>;

impl<F: Application> System<F> {
    /// The walk of `large_all_connected(start, search, stack, false, null)` (0x60cde0) with a search of
    /// `DCM2_scalable` or of `DCM2_scale_or_affine`. O((n + b + t) log n) in the nodes, the bonds, and the terms that
    /// the walk goes to.
    ///
    /// # Panics
    ///
    /// For a set or a node that is not a geometry, a star node, a variable, or an equal size (task B.5), and where the
    /// visits of the nodes panic.
    pub(super) fn search_walk(&self, start: Id<GNode>, search: &mut Search, flags: &mut WalkFlags) {
        let mut stack: NextNodes = vec![(WalkNode::G(start), None)];
        let mut seen = BTreeSet::new();
        let mut visits = Vec::new();
        while let Some((node, caller)) = stack.pop() {
            if seen.insert(node)
                && let WalkNode::G(g) = node
            {
                visits.push(g);
            }
            let mut next = NextNodes::new();
            match node {
                WalkNode::G(g) if self.g_nodes[g].equal_size.is_some() => {
                    self.search_equal_size(g, caller, search, flags, &mut next);
                }
                WalkNode::G(g) => self.search_g_node(g, caller, search, flags, &mut next),
                // `DCM2_d_node::all_connected` (0x3fe1c0): the g nodes of the bond +120 and of its pair, each with the
                // caller node of the d node (null).
                WalkNode::D(d) => {
                    // `DCM2_curve_length_d_node::all_connected` (slot 38, 0x2f4f30) gives its solve object first, then
                    // calls the base function with a null caller node.
                    let caller = if self.d_nodes[d].kind.0 == CURVE_LENGTH {
                        next.push((WalkNode::G(self.curve_length_solve_object(d)), None));
                        None
                    } else {
                        caller
                    };
                    for h in self.d_nodes[d].bonds {
                        next.push((WalkNode::G(self.bonds[h].g_node), caller));
                    }
                }
                WalkNode::E(e) => self.search_e_node(e, caller, search, flags, &mut next),
            }
            stack.extend(next.into_iter().rev());
        }
        flags.visits.push(visits);
    }

    /// `DCM2_g_node_data::all_connected(search, caller)` (0x5df9b0) with a search. O(b + r + t) in the bonds, the
    /// radius bonds, and the cf nodes of `g`.
    ///
    /// 1. With `abort` (a search of `DCM2_scale_or_affine` that is not valid), or with the flag of the data: only
    ///    `exit_function`.
    /// 2. The flag, and `g_hit` ([`Self::search_g_hit`]), which always gives `true`.
    /// 3. `all_con_hn` ([`Self::search_all_con_hn`]), `all_con_hr` ([`Self::search_all_con_hr`]), and the cf list
    ///    ([`Self::search_cf_list`]).
    /// 4. `exit_function`, also after step 1: the g hitter of a search of `DCM2_scale_or_affine` registers `g`, and
    ///    makes the search not valid if `g` is one of its flagged nodes (a5 or a6, and the nodes of the searches before
    ///    in the same phase). If the search is not valid, `on_exit` moves the registered nodes into the flagged nodes.
    ///    The null g hitter of `DCM2_scalable` does nothing. Measured with `gdb` in `gen_9703_30`: the affine search
    ///    of the fourth start, which the walk of the second start reached after its abort, records no d node.
    ///
    /// A star g node (the type 15) has the node data walk of a geometry: the star classes keep the base `parent` (slot
    /// 48, 0x269a90) and `position_only_partner` (slot 59, 0x5e53b0), which read the split data (+112, null in the
    /// port), and their star d nodes keep the base slot 82 (`prune_angle_component`, 0x3fe240, which gives 0).
    /// Measured in the relocations of the vtables of the five star classes and of three star d node classes. A hub of a
    /// PGM loop (the type 24) is the same: the vtables 0xe09ad0 and 0xe0a680 have the base slots 48 and 59, and the
    /// spoke d node (0xe0b248) has the base slot 82 (read with `gdb`).
    ///
    /// # Panics
    ///
    /// For a set or a node that is not a geometry, a star node, or a variable (task B.5), and where the steps panic.
    fn search_g_node(
        &self,
        g: Id<GNode>,
        caller: Option<Caller>,
        search: &mut Search,
        flags: &mut WalkFlags,
        next: &mut NextNodes,
    ) {
        let solve_object = self.curve_length_solve_d_node(g);
        if !search.aborted() && flags.g.insert(g) {
            if let Some(d) = solve_object {
                // `DCM2_curve_length_solve_object::all_connected` (0x2694e0): the flag, then the curve with the caller
                // node, with no hit and no `exit_function`.
                next.push((WalkNode::G(self.bonds[self.d_nodes[d].bonds[0]].g_node), caller));
                return;
            }
            let geometry = self.geometry(g);
            assert!(
                geometry.kind == GeometryKind::STAR_NODE
                    || geometry.kind == GeometryKind::PGM_LOOP_HUB_NODE
                    || self.is_variable_g(g)
                    || geometry.type_bit & (NOT_GEOMETRY_BITS | SET_TYPE_BITS) == 0,
                "DCM2_g_node_data::all_connected (0x5df9b0) of a set or a node of the type {} that is not a geometry \
                 comes with task B.5",
                geometry.kind.0
            );
            self.search_g_hit(g, search);
            self.search_all_con_hn(g, caller, search, next);
            self.search_all_con_hr(g, search, next);
            self.search_cf_list(g, next);
        }
        // `exit_function` (0x26d860, 0x26d810) with a `DCM2_invalid_graph_g_hitter`: `register_ghit`, then
        // `hit_invalid_piece_of_graph`, and `on_exit` if the search is not valid.
        if search.abort {
            search.registered.push(g);
            if search.invalid.contains(&g) {
                search.valid = false;
            }
            if !search.valid {
                let registered = std::mem::take(&mut search.registered);
                search.invalid.extend(registered);
            }
        }
    }

    /// `DCM2_g_node_data::all_con_hn(search, caller)` (0x5df770) with a search: the bonds of `g`. O(b).
    ///
    /// For each bond h of the list (+168) from the head, also the passive bonds, other than the caller bond:
    ///
    /// 1. A bond of [`Self::all_con_hn_skips`] (a d node internal to a set, slot 262) gives nothing.
    /// 2. `d_hit` ([`Self::search_d_hit`]). With `false`, h gives nothing.
    /// 3. The partner goes into `next` with the other bond of the d node as its caller bond. A d node with its two
    ///    ends on `g` gives no partner.
    /// 4. A d node with a variable: `variable_v_hit` (slot 7, 0x269ae0) gives `true`, and the variable g node (slot
    ///    309 of the g node of the cf node, `variable_g`) goes into `next`. Else an internal distance of an
    ///    EQUAL_DISTANCE gives its equal size (slot 77), with its hes node (slot 76) as the caller node.
    ///
    /// A d node with its two ends on `g` gives no partner. A curve length d node (the type 25) with no t nodes gives its
    /// solve object (slot 305) with no caller node.
    ///
    /// # Panics
    ///
    /// For a curve length d node with no solve object (before its first `initialise`).
    fn search_all_con_hn(&self, g: Id<GNode>, caller: Option<Caller>, search: &mut Search, next: &mut NextNodes) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if caller == Some(Caller::Bond(h)) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let variable = self.v_variable_g(VNode::D(d));
            let internal_equal = self.an_internal_equal_dimension(d);
            if self.all_con_hn_skips(g, d, variable.is_some()) {
                continue;
            }
            if !self.search_d_hit(h, search) {
                continue;
            }
            let pair = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            let partner = self.bonds[pair].g_node;
            if partner != g {
                next.push((WalkNode::G(partner), Some(Caller::Bond(pair))));
            } else if self.d_nodes[d].kind.0 == CURVE_LENGTH && !self.use_t_nodes(self.partition_of(g)) {
                // Slot 305 (`solve_object`) of the curve length d node, with a null caller node.
                next.push((WalkNode::G(self.curve_length_solve_object(d)), None));
            }
            if let Some(v) = variable {
                next.push((WalkNode::G(v), None));
            } else if internal_equal {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal distance of an EQUAL_DISTANCE has its equal size (slot 77)");
                next.push((WalkNode::G(size), Some(Caller::Hes(d))));
            }
        }
    }

    /// `DCM2_g_node_data::all_con_hr(search)` (0x5df600) with a search: the radius bonds of `g`. O(r).
    ///
    /// For each radius bond of the list (+176), also the passive bonds, `r_hit` ([`Self::search_r_hit`]). With
    /// `true`, the variable of the r node (+128, `DCM_add_vr`) goes into `next` with no caller node. Slot 77
    /// (`equal_size`) of a plain r node is the base function, thus an r node with no variable gives no next node.
    fn search_all_con_hr(&self, g: Id<GNode>, search: &mut Search, next: &mut NextNodes) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let active = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
        for (i, h) in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .enumerate()
        {
            let r = self.radius_bonds[h].r_node;
            if self.search_r_hit(r, i >= active, search)
                && let Some(v) = self.v_variable_g(VNode::R(r))
            {
                next.push((WalkNode::G(v), None));
            }
        }
    }

    /// The cf list (+344) of `g` in `DCM2_g_node_data::all_connected` (0x5df9b0): for each cf node from the head,
    /// slot 8 of the two searches (0x269ae0) gives `true`, and the owner of the cf node (+56) goes into `next` with
    /// no caller node (`next(v_node)`, 0x26d580). O(t) in the cf nodes of `g`, and O(e·t) for a geometry.
    ///
    /// The cf list and its sequence come from [`Self::cf_list`]. An r node (`DCM2_r_node::all_connected`, 0x93ddc0)
    /// gives only its geometry (+120, its g node) to slot 2 of the search with its caller node, thus the port puts that
    /// geometry into `next` in the place of the r node.
    fn search_cf_list(&self, g: Id<GNode>, next: &mut NextNodes) {
        next.extend(self.cf_list(g).into_iter().map(|(owner, _)| match owner {
            CfOwner::E(e) => (WalkNode::E(e), None),
            CfOwner::D(d) => (WalkNode::D(d), None),
            CfOwner::R(r) => (WalkNode::G(self.radius_bond_owner(r)), None),
        }));
    }

    /// `DCM2_e_node::all_connected(search, caller)` (0x458b10) with a search. O(t) in the terms of `e`.
    ///
    /// An e node with the flag of the data gives nothing. Else it gets the flag and `e_hit` (slot 6,
    /// [`Self::search_e_hit`]), which gives `true`. Then the g node of each term of the stack (+240), from the top,
    /// goes into `next` with the caller node of `e`: slot 309 (`variable_g`) of a variable gives the variable, and a
    /// geometry term gives its geometry.
    fn search_e_node(
        &self,
        e: Id<ENode>,
        caller: Option<Caller>,
        search: &mut Search,
        flags: &mut WalkFlags,
        next: &mut NextNodes,
    ) {
        if !flags.e.insert(e) {
            return;
        }
        self.search_e_hit(e, search);
        next.extend(self.e_nodes[e].terms.iter().map(|t| (WalkNode::G(t.variable), caller)));
    }

    /// `e_hit` of the two searches: `DCM2_scalable_search::e_hit` (0x26c370) and `DCM2_affine_search::e_hit`
    /// (0x26a010). The result is always `true`. O(t) in the terms of `e`.
    ///
    /// The affine search becomes not valid. The scalable search becomes not valid for an e node that is not scale
    /// invariant ([`Self::e_scale_invariant`]). A valid scalable search with the byte +40 adds the rows of the e node
    /// (slot 64, 1) to the dword +76.
    ///
    /// # Panics
    ///
    /// For the byte +40 (the localised modes, task K.5), and where [`Self::e_scale_invariant`] panics.
    fn search_e_hit(&self, e: Id<ENode>, search: &mut Search) {
        if search.kind == SearchKind::Affine || !self.e_scale_invariant(e) {
            search.valid = false;
            return;
        }
        assert!(
            !(search.valid && search.count),
            "the rows of DCM2_scalable_search::e_hit (0x26c370) in a localised mode come with task K.5"
        );
    }

    /// `DCM2_e_node::scale_invariant()` (slot 108, 0x458d50). O(t) in the terms of `e`.
    ///
    /// 1. An equation that is not linear (`DCM2_equation::linear_equation`, 0x45d760) is not scale invariant. Only
    ///    `DCM2_linear_equation` (0x45d870) gives `true`: a non-linear equation and the `DCM2_linear_inequality` of a
    ///    `DCM_RIGID_LINEAR_INEQUALITY` (the type 4) give `false`. `gdb` measured the type 4 in the `ineq` session of
    ///    the seed 3502: `correct_fix_scaling_freedom` (0xab0e50) reads the linear inequality e record first, and
    ///    returns 1 with no scalable freedom.
    /// 2. An angle equation (slot 153, 0x458c70) is scale invariant: an e node with terms, whose equation is a linear
    ///    expression (slot 7, which is `linear_equation`), and with a term of an angle freedom
    ///    (`DCM2_cf_node::angle_freedom`, 0x2d3ec0: the variable of the term has an angular freedom).
    /// 3. An equation that is not explicitly rigid (the type 3) and whose constant is not fixed (bit 0 of the flags
    ///    +20) is not scale invariant.
    /// 4. Else the result is |value| ≤ L (manager globals +88, `comisd` with `setbe`: a NaN gives `true`). The value
    ///    of a fixed constant (`DCM2_linear_equation::value`, 0x45c860) is the constant +40 plus the offset +24.
    ///
    /// # Panics
    ///
    /// For an explicitly rigid linear equation (the type 3): `add_e` of the port does not make one (task B.2).
    ///
    /// `DCM2_inequality_e_node` has its own slot 108 (0x65af10, which also gives `linear_equation` and
    /// `non_linear_equation` of that class): the result is always `false`. `gdb` measured it in the `ineq` session
    /// of the seed 24: `correct_fix_scaling_freedom` (0xab0e50) of a last chance subdiagram reads the inequality e
    /// record first, and returns 1 with no scalable freedom.
    #[must_use]
    pub fn e_scale_invariant(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        if node.class == EClass::Inequality {
            return false;
        }
        let equation = node.equation;
        if matches!(equation.kind, EType::NON_LINEAR | EType::RIGID_LINEAR_INEQUALITY) {
            return false;
        }
        if self.e_angle_equation(e) {
            return true;
        }
        let rigid = equation.kind == EType::RIGID_LINEAR;
        if !rigid && equation.flags & 1 == 0 {
            return false;
        }
        assert!(
            !rigid,
            "DCM2_e_node::scale_invariant (0x458d50) of a rigid linear equation comes with task B.2"
        );
        jbe(
            (equation.constant + equation.offset).abs(),
            self.globals.resolutions.linear,
        )
    }

    /// `DCM2_e_node::angle_equation()` (slot 153, 0x458c70): an e node with terms, whose equation is a linear
    /// expression (slot 7 of the equation, `DCM2_equation::linear_equation`, 0x45d760: not a non-linear equation),
    /// and with a term of an angle freedom (`angle_freedom`, 0x2d3ec0). O(t) in the terms of `e`.
    ///
    /// `DCM2_inequality_e_node` has its own slot 153 (0x65aeb0): the stack of the terms (+240) has an item, and the
    /// term of the bottom item has an angle freedom. The equation is not read.
    #[must_use]
    pub fn e_angle_equation(&self, e: Id<ENode>) -> bool {
        let node = &self.e_nodes[e];
        if node.class == EClass::Inequality {
            return node.terms.first().is_some_and(|t| self.angle_freedom(t.variable));
        }
        node.equation.kind != EType::NON_LINEAR
            && !node.terms.is_empty()
            && node.terms.iter().any(|t| self.angle_freedom(t.variable))
    }

    /// `DCM2_cf_node::angle_freedom()` (0x2d3ec0) of a term on `g`: slot 309 (`variable_g`) gives a variable, and
    /// `DCM2_variable_g_node::angular_freedoms` (0xb7c2b0) is more than 0. The variable of a dimension has an angular
    /// freedom if its dimension is an angle (slot 105, of a d node or of an r node). A free variable has one only with
    /// an ic node of the type 5 (+536), which the port does not make. A geometry term gives `false`. O(n) in the g
    /// nodes for the variable of a chain.
    fn angle_freedom(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        if let Some(public) = node.public_variable.as_ref() {
            return match public.dimension {
                Some(VNode::D(d)) => self.d_an_angle(d),
                Some(VNode::R(r)) => self.r_an_angle(r),
                None => false,
            };
        }
        node.variable
            .as_ref()
            .is_some_and(|chain| self.d_an_angle(chain.d_node))
    }

    /// `DCM2_equal_size::all_connected(search, caller)` (0x269950) with a search. O(h + b + r) in the hes nodes, the
    /// bonds, and the radius bonds of the equal size `g`.
    ///
    /// 1. With `abort`: nothing.
    /// 2. `DCM2_equal_size::second_visit` (0x269860): an equal size with the flag gives nothing (slot 22,
    ///    `flag_equal_size`, is the base function). Else it gets the flag. With a hes node as the caller node, slot 16
    ///    (`hes_hit`, [`Self::search_hes_hit`]) decides, and else `g_hit`. With `false`, the equal size gives nothing.
    /// 3. For each hes node of the list (+528) from the head that slot 17 of the search accepts, the g nodes of the
    ///    two bonds of its d node go into `next` with no caller node. The scalable search accepts an active hes node
    ///    (`DCM2_subdiagram_data::variable_v_hit`, 0x269c90: +52 is 0), and the affine search accepts none.
    /// 4. `all_con_hn` and `all_con_hr` of the node data of the equal size.
    ///
    /// The function does not call `exit_function`.
    fn search_equal_size(
        &self,
        g: Id<GNode>,
        caller: Option<Caller>,
        search: &mut Search,
        flags: &mut WalkFlags,
        next: &mut NextNodes,
    ) {
        if search.aborted() || !flags.g.insert(g) {
            return;
        }
        let hit = match caller {
            Some(Caller::Hes(_)) => self.search_hes_hit(g, search),
            _ => {
                self.search_g_hit(g, search);
                true
            }
        };
        if !hit {
            return;
        }
        if search.kind == SearchKind::Scalable {
            let size = self.equal_size(g);
            for &d in size.hes.iter().take(size.active) {
                for h in self.d_nodes[d].bonds {
                    next.push((WalkNode::G(self.bonds[h].g_node), None));
                }
            }
        }
        self.search_all_con_hn(g, caller, search, next);
        self.search_all_con_hr(g, search, next);
    }

    /// `hes_hit` (slot 16) of the two searches for a hes node of the equal size `g`. O(b) in the bonds of `g`.
    ///
    /// - `DCM2_scalable_search::hes_hit` (0x26ad50): `DCM2_equal_size_util(g)` (0x486770). If one node of the util is
    ///   not free, or `g` has an active radius bond (the count +16 of the list +176), the search becomes not valid.
    ///   The result is `true`.
    /// - The affine search has the base `DCM2_all_connected_data::hes_hit` (0x269b00), which gives `false`.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals (`DCM2_equal_size_util`, task B.4).
    fn search_hes_hit(&self, g: Id<GNode>, search: &mut Search) -> bool {
        if search.kind == SearchKind::Affine {
            return false;
        }
        let counts = self.equal_size_util_counts(g);
        if !counts.free || counts.active_radius > 0 {
            search.valid = false;
        }
        true
    }
}
