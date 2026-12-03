//! `DCM2_subdiagram::well_defined()` (0xaae150) and the two steps of `set_solved_statuses` (0xb4ca80) that read the
//! numeric computing object of a node.
//!
//! The scenario `k2_over_defined_point` measures four calls of `well_defined` with `gdb`, from 0xb4cfc0 in
//! `set_solved_statuses`: one for each of the free points 6 and 5 in each of the two solves. The subdiagram has no
//! fixed neighbour and +361 is 0. The first call reads the state 2 of the constructor, writes 1, and gives 0. The
//! next calls read 1 and give 0. Thus the points keep the status 13 (under defined).

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{GNode, VNode};

/// The type bits that are not a geometry (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;

/// Bit 0 of the d node flag word +296: the d node is an identity
const D_IDENTITY: u32 = 1;

/// The under-defined bit set (+508) that `group_status_correction_1` gives (`make_under_defined(n, 16)`)
const UNDER_DEFINED_BITS: i32 = 16;

/// The internal status `WELL_DEF`.
const WELL_DEF: i32 = 12;

/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;

/// The state +352 of a subdiagram after `well_defined` with the result `true`.
const WELL_DEFINED: i32 = 0;

/// The state +352 of a subdiagram after `well_defined` with the result `false`.
const NOT_WELL_DEFINED: i32 = 1;

/// The state +352 that the constructor of a subdiagram (0xabd7d0) writes.
const NOT_KNOWN: i32 = 2;

/// `DCM2_numeric_v::required(a1)` (0x74e4b0) of the statuses of a v record (+24, the count +16): with m the maximum
/// of the statuses, m 2 or 3 gives `true`, another m that is not 0 gives `false`, and m = 0 gives `a1`. O(r) in the
/// statuses.
///
/// # Panics
///
/// For a record with no status (the original reads the first status).
fn numeric_v_required(statuses: &[i32], a1: bool) -> bool {
    let m = statuses
        .iter()
        .copied()
        .max()
        .expect("required (0x74e4b0) reads the first status of the v record");
    if m == 0 { a1 } else { matches!(m, 2 | 3) }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::well_defined()` (0xaae150): `true` if the members of the subdiagram are well defined. The
    /// state +352 keeps the result. O(v + f) in the v records and the fixed neighbours.
    ///
    /// 1. The state 0 gives `true`, and the state 1 gives `false`.
    /// 2. In the state 2, the result is `false` and the state becomes 1, unless +361 is set, the subdiagram has more
    ///    than two fixed neighbours (+80), and +370 is clear.
    /// 3. In that case, a v record whose node is not slot 75 (`fixed_value`, `d_fixed_value` or the rigid bit of an r
    ///    node), is slot 82 (`renormalised`), and is `required(0)` (0x74e4b0, `numeric_v_required`), or a fixed
    ///    neighbour with +140 more than 1 and a status other than 12, also gives `false` and the state 1. Else the
    ///    state becomes 0, and the result is `true` (+361).
    ///
    /// # Panics
    ///
    /// For a state other than 0, 1, and 2.
    pub fn subdiagram_well_defined(&self, s: &mut Subdiagram) -> bool {
        match s.well_defined_state {
            WELL_DEFINED => return true,
            NOT_KNOWN => {}
            state => {
                // The original gives 0 for each state other than 0 and 2. Only 0, 1, and 2 occur.
                assert!(
                    state == NOT_WELL_DEFINED,
                    "the state {state} of well_defined (0xaae150) does not occur"
                );
                return false;
            }
        }
        if !(s.well_defined && s.fixed.len() > 2 && !s.flag_370) {
            s.well_defined_state = NOT_WELL_DEFINED;
            return false;
        }
        let v_blocks = s.v.iter().any(|v| {
            let (fixed_value, renormalised) = match v.node {
                VNode::D(d) => (self.d_fixed_value(d), self.d_renormalised(d)),
                VNode::R(r) => (self.r_nodes[r].rigid, self.r_renormalised(r)),
            };
            !fixed_value && renormalised && numeric_v_required(&v.statuses, false)
        });
        let fixed_blocks = s
            .fixed
            .iter()
            .any(|r| self.g_nodes[r.node].fixed.0 > 1 && self.s_status(r.node) != WELL_DEF);
        if v_blocks || fixed_blocks {
            s.well_defined_state = NOT_WELL_DEFINED;
            return false;
        }
        s.well_defined_state = WELL_DEFINED;
        true
    }

    /// The two steps of `set_solved_statuses` (0xb4ca80, the decompiled lines 153 thru 190) that read the computing
    /// object (+304) of a node of the resolved list, in this order. O(n) in the nodes.
    ///
    /// 1. For each node: a free geometry node (+140 more than 1) with the internal status 13 asks slot 110 of its
    ///    computing object. Only `DCM2_numerical_g_node` overrides that slot (0x35d660, measured in the vtables of the
    ///    chain g node, the resolved set, and the numeric node): [`Self::subdiagram_well_defined`]. A `true` result
    ///    gives the status 12 and +508 = 0.
    /// 2. For each node: `DCM2_g_node::group_status_correction_1` (0x5f9b80, [`Self::group_status_correction_1`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::subdiagram_well_defined`].
    pub fn numeric_status_corrections(&mut self, nodes: &[Id<GNode>]) {
        for &g in nodes {
            let Some(c) = self.numeric_computing_object(g) else {
                continue;
            };
            let node = &self.g_nodes[g];
            if self.geometry(g).type_bit & NOT_GEOMETRY != 0 || matches!(node.fixed.0, 0 | 1) {
                continue;
            }
            if self.s_status(g) != UNDER_DEF {
                continue;
            }
            let mut s = self.g_nodes[c]
                .subdiagram
                .take()
                .expect("a numeric computing object has a subdiagram");
            let well_defined = self.subdiagram_well_defined(&mut s);
            self.g_nodes[c].subdiagram = Some(s);
            if well_defined {
                // Slot 29 (`set_status(12, 0)`), then +508 becomes 0.
                self.set_node_status(g, WELL_DEF);
                self.g_nodes[g].underdefined = 0;
            }
        }
        for &g in nodes {
            self.group_status_correction_1(g);
        }
    }

    /// `DCM2_g_node::group_status_correction_1()` (0x5f9b80): a well-defined circle on two well-defined points that a
    /// numeric node solves becomes under defined, with the two points and the far ends of its CONCENTRIC bonds. O(b²)
    /// in the bonds of the circle and of its neighbours.
    ///
    /// 1. The node must be a circle (the types 2 and 12) with the status 12, a computing object (+304) for which
    ///    slot 124 (`numerical_g_node`) is not null, and +140 not 0. An identity bond among the first bonds of the
    ///    list +168 (the count +16) to a node that is fixed (+140 is 0) or that has a fixed set (`fixed_set(h, null)`)
    ///    stops the function.
    /// 2. `store_all_active(stack, null)` (0x5e85d0) must give more than one bond. From the top of that stack, each
    ///    bond to a node with the status 12 must be a COINCIDENT to a point, and goes onto a second stack. Each other
    ///    bond to a node with the status 12 stops the function. The second stack must have two bonds.
    /// 3. The two points (the top first) must pass `point_ok` ([`Self::gsc_point_ok`]).
    /// 4. `store_all_bonds(CONCENTRIC, stack, null)` (0x5ecc80): for each bond from the top, the active bonds of the
    ///    far node (from the top) to a node that is not of the identity class of the circle (+144) must go to a node
    ///    with a status other than 12 and +140 not 0. Else the function stops. Each far node goes onto a third stack.
    /// 5. `make_under_defined(n, 16)` ([`Self::make_under_defined`]) of the circle, the two points, and each node of
    ///    the third stack from the top.
    pub fn group_status_correction_1(&mut self, g: Id<GNode>) {
        let node = &self.g_nodes[g];
        let circle = matches!(self.geometry(g).kind.0, 2 | 12);
        if !circle || self.s_status(g) != WELL_DEF || self.numeric_computing_object(g).is_none() || node.fixed.0 == 0 {
            return;
        }
        let count = usize::try_from(node.bond_counts.0[0]).unwrap_or(0);
        for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds)
            .into_iter()
            .take(count)
        {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            if self.fixed_set_node(self.bonds[pair].g_node, Some(pair)).is_some() {
                return;
            }
        }
        let mut stack = Vec::new();
        self.store_active_bonds(g, None, &mut stack);
        if stack.len() <= 1 {
            return;
        }
        let mut points = Vec::new();
        while let Some(h) = stack.pop() {
            let other = self.other_node(h);
            if self.s_status(other) != WELL_DEF {
                continue;
            }
            if self.geometry(other).kind.0 != 0 || self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT
            {
                return;
            }
            points.push(h);
        }
        let [second, first] = points[..] else {
            return;
        };
        let (a, b) = (self.other_node(first), self.other_node(second));
        if !self.gsc_point_ok(a, g) || !self.gsc_point_ok(b, g) {
            return;
        }
        let mut concentric = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::CONCENTRIC, None, &mut concentric);
        let class = self.g_nodes[g].identity_class;
        let mut far = Vec::new();
        while let Some(h) = concentric.pop() {
            let x = self.other_node(h);
            let mut bonds = Vec::new();
            self.store_active_bonds(x, None, &mut bonds);
            while let Some(k) = bonds.pop() {
                let y = self.other_node(k);
                let identity = self.g_nodes[y].identity_class;
                if identity > 0 && identity == class {
                    continue;
                }
                if self.s_status(y) == WELL_DEF || self.g_nodes[y].fixed.0 == 0 {
                    return;
                }
            }
            far.push(x);
        }
        for n in [g, a, b] {
            self.make_under_defined(n, UNDER_DEFINED_BITS);
        }
        while let Some(x) = far.pop() {
            self.make_under_defined(x, UNDER_DEFINED_BITS);
        }
    }

    /// `point_ok(p, circle)` (0x5e8780): `true` if exactly one active bond of the point `p` (`store_all_active`,
    /// 0x5e85d0, from the top), to a node that is not of the identity class of `circle`, goes to a node with the
    /// status 12 or with +140 0, and if each such node is a line (the type 1). The original gives that line or null.
    /// O(b) in the bonds of the point.
    #[must_use]
    pub fn gsc_point_ok(&self, p: Id<GNode>, circle: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_active_bonds(p, None, &mut stack);
        let class = self.g_nodes[circle].identity_class;
        let mut count = 0;
        while let Some(h) = stack.pop() {
            let x = self.other_node(h);
            let identity = self.g_nodes[x].identity_class;
            if identity > 0 && identity == class {
                continue;
            }
            if self.s_status(x) != WELL_DEF && self.g_nodes[x].fixed.0 != 0 {
                continue;
            }
            count += 1;
            if self.geometry(x).kind.0 != 1 {
                return false;
            }
        }
        count == 1
    }

    /// `DCM2_g_node_util::make_under_defined(g, bits)` (0x60b8a0): `g` and its identicals get slot 29 with the status
    /// 13 and the under-defined bit set `bits` (+508). O(n + b) in the identicals.
    ///
    /// The identicals come from `stack_identicals(g, flag, stack, null, true, false, false, true)` (0x606310): the
    /// node, then the other node of each bond of the list +168 with an identity d node (bit 0 of +296) that does not
    /// have two passive bonds, then the split children (`child(i)` from the index 0). The writes do not depend on the
    /// sequence.
    pub fn make_under_defined(&mut self, g: Id<GNode>, bits: i32) {
        let mut flag = BTreeSet::new();
        self.under_defined_identicals(g, &mut flag);
        for n in flag {
            self.set_node_status(n, UNDER_DEF);
            self.g_nodes[n].underdefined = bits;
        }
    }

    /// The recursion of `stack_identicals` (0x606310) for [`Self::make_under_defined`]. O(n + b).
    pub(crate) fn under_defined_identicals(&self, g: Id<GNode>, flag: &mut BTreeSet<Id<GNode>>) {
        flag.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let both_passive = self.bonds[h].passive && self.bonds[pair].passive;
            if both_passive || self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.bonds[pair].g_node;
            if !flag.contains(&other) {
                self.under_defined_identicals(other, flag);
            }
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for c in children {
            if c != g && !flag.contains(&c) {
                self.under_defined_identicals(c, flag);
            }
        }
    }

    /// The computing object (+304) of a node if it is a numeric node, which has a subdiagram. O(1).
    fn numeric_computing_object(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g]
            .computing_object
            .filter(|&c| self.g_nodes.contains(c) && self.g_nodes[c].subdiagram.is_some())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::order::tests::points;

    /// The measured path of `k2_over_defined_point`: +361 is clear, thus the first call writes 1, and each call gives
    /// `false`. The state 0 gives `true`.
    #[test]
    fn well_defined_keeps_its_result_in_the_state() {
        let (s, g) = points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let mut sub = Subdiagram::new(g[0], false);
        assert_eq!(sub.well_defined_state, 2);
        assert!(!s.subdiagram_well_defined(&mut sub));
        assert_eq!(sub.well_defined_state, 1);
        assert!(!s.subdiagram_well_defined(&mut sub));
        sub.well_defined_state = 0;
        assert!(s.subdiagram_well_defined(&mut sub));
        // +361 with two fixed neighbours or less does not start the loops.
        sub.well_defined_state = 2;
        sub.well_defined = true;
        assert!(!s.subdiagram_well_defined(&mut sub));
    }

    /// Three fixed neighbours with no v record give `true` and the state 0. A neighbour that is free (+140 more than
    /// 1) with a status other than 12 gives `false` and the state 1.
    #[test]
    fn well_defined_walks_the_fixed_neighbours() {
        let (mut s, g) = points(&[[0.0, 0.0], [4.0, 0.0], [1.0, 0.0], [2.0, 2.0]], &[0, 2, 3]);
        let mut sub = Subdiagram::new(g[1], false);
        s.collect_members(&mut sub);
        assert_eq!(sub.fixed.len(), 3);
        // The v records are not renormalised, thus they do not change the result.
        assert!(
            sub.v
                .iter()
                .all(|v| matches!(v.node, VNode::D(d) if !s.d_renormalised(d)))
        );
        sub.well_defined = true;
        assert!(s.subdiagram_well_defined(&mut sub));
        assert_eq!(sub.well_defined_state, 0);
        let neighbour = sub.fixed[0].node;
        s.g_nodes[neighbour].fixed = s.g_nodes[g[1]].fixed;
        assert!(s.g_nodes[neighbour].fixed.0 > 1);
        s.set_node_status(neighbour, UNDER_DEF);
        sub.well_defined_state = 2;
        assert!(!s.subdiagram_well_defined(&mut sub));
        assert_eq!(sub.well_defined_state, 1);
        s.set_node_status(neighbour, WELL_DEF);
        sub.well_defined_state = 2;
        assert!(s.subdiagram_well_defined(&mut sub));
    }

    /// `required` (0x74e4b0): the maximum of the statuses decides, and a maximum of 0 gives the flag.
    #[test]
    fn required_reads_the_maximum_status() {
        assert!(numeric_v_required(&[0, 3, 1], false));
        assert!(numeric_v_required(&[2], false));
        assert!(!numeric_v_required(&[1, 4], true));
        assert!(numeric_v_required(&[0, 0], true));
        assert!(!numeric_v_required(&[0], false));
    }

    /// A free member with the status 13 of a numeric node asks `well_defined`, which writes the state 1.
    #[test]
    fn a_free_member_of_a_numeric_node_asks_well_defined() {
        let (mut s, g) = points(&[[10.0, 0.0], [11.0, 0.0]], &[]);
        let sub = Subdiagram::new(g[0], false);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        s.g_nodes[g[1]].subdiagram = Some(Box::new(sub));
        s.g_nodes[g[0]].computing_object = Some(g[1]);
        s.g_nodes[g[0]].s_status[k] = UNDER_DEF;
        assert!(!matches!(s.g_nodes[g[0]].fixed.0, 0 | 1));
        s.numeric_status_corrections(&[g[0], g[1]]);
        let state = s.g_nodes[g[1]].subdiagram.as_ref().map(|x| x.well_defined_state);
        assert_eq!(state, Some(1));
        // A node with a different status does not ask.
        s.g_nodes[g[1]]
            .subdiagram
            .as_mut()
            .expect("the subdiagram")
            .well_defined_state = 2;
        s.g_nodes[g[0]].s_status[k] = WELL_DEF;
        s.numeric_status_corrections(&[g[0]]);
        let state = s.g_nodes[g[1]].subdiagram.as_ref().map(|x| x.well_defined_state);
        assert_eq!(state, Some(2));
    }
}
