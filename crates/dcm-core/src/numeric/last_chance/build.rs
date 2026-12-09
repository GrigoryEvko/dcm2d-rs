//! `DCM2_lc_sub_dependants::build` (0x671b30) and the query walk of its visitor `DCM2_lc_query_dep_data` (vtable
//! 0xde73a0).
//!
//! `collect` (0x67b480) gives `build` the four stacks of the dependants ([`LcStacks`]). `build` gives a new flag F to
//! each node that the subdiagram solves for sure: a member (the flag +17416), a node with one of the type bits
//! 0x4000380, a split parent, a split child, and each fixed support. Then it reads each g node from the top of the
//! g stack, and each fixed support from the top of its stack. A node with the flag F goes onto the new stack. An equal
//! size waits for the end. Each other node gets a query walk, which looks for a dependency on a node with the flag F.
//! A node with a dependency goes onto the new stack and gets the flag F. A node with no dependency goes onto the
//! stack of the sub-dependants (+21776), which `DCM2_lc_sub_dependants::compute` (0x673760) computes after the solve
//! of the subdiagram. Thus each new stack is the reversed copy of its input stack, without the sub-dependants.
//!
//! The slots of `DCM2_lc_query_dep_data` (read with `gdb` from the live vtable): `g_hit` (slot 3) and `set_hit`
//! (slot 9) are 0x66d3d0, `d_hit` (slot 4, 0x675960), `r_hit` (slot 5, the base 0x269af0), `parent_hit` (slot 10,
//! 0x67d2d0, gives 1), `child_hit` (slot 11, 0x67d2e0, gives 1), `renormalised_bond_hit` (slot 12, 0x66d3a0), slot 13
//! (0x269b00, gives 0), `computing_object_hit` (slot 14, 0x67d2f0, gives 1), `hes_hit` (slot 16, 0x66ebc0),
//! `leaving_equal_size` (slot 17, 0x66d420), `exit_function` (slot 20, the base 0x269b20, does nothing), `abort` (slot
//! 21, 0x67d370), and `flag_equal_size` (slot 22, 0x67d360, gives 0). `abort` gives the byte +80, which a hit sets
//! when it finds a node with the flag F. Thus the walk stops at the next node after the first find.
//!
//! Measured with `gdb` in `x2_comsol_polygon` (step 633, the two calls of `build` at the aborts 3401 and 3505): the
//! g stack has 22 nodes. The members 61, 5, 9, and 64 have the flag +17416, and 11 other nodes are split parents or
//! children. The query walks start from the nodes 8, 10, 4, 6, and 7, in this sequence, and each one finds a
//! dependency. In the walk from 7, `double_passive_allowed(h, false)` of the EQUAL_DISTANCE d node 53 (two passive
//! bonds, to the node 5) gives 1. The two equal sizes go onto the new g stack at its top: first the equal size near
//! the bottom of the g stack, then the other one. Each one has a defining hes node (the d nodes 102 and 104) whose
//! two ends have the flag F. The stack of the sub-dependants stays empty. The port gives the same walks, the same
//! `d_hit` results, and the same four stacks as the first call. In the second call, the bonds of the nodes 8, 10, and
//! 4 have a different sequence, thus the `d_hit` calls of the walks have a different sequence.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::LastChance;
use super::dependants::{LcCf, LcStacks, LcVisitor, NO_LC_BOND};
use crate::model::arena::Id;
use crate::numeric::subdiagram::VRecord;
use crate::system::System;
use crate::system::directed::DirectedClass;
use crate::system::e_node::ENode;
use crate::system::nodes::{Bond, DNode, GNode, RNode, RadiusBond, VNode};

/// The type bits that give the flag F in `build` (0x4000380, decompiled line 224)
const BUILD_TYPE_BITS: u32 = 0x0400_0380;
/// Bit 13 (the bit 0x20 of the byte +489) of the g node flag word +488: `build` pushes the chains (+248) of such a
/// node onto the stack of the sub-dependants
const CHAINS_BIT: u32 = 0x2000;

/// The visitor `DCM2_lc_query_dep_data` of one query walk of `build` (decompiled lines 435 thru 448). Each field
/// gives its offset in the object.
struct QueryWalk<'a> {
    /// The g nodes with the flag of the walk (+8)
    walked: BTreeSet<Id<GNode>>,
    /// The g nodes with the flag F of `build` (the copy at +56, with the bit at +64)
    flag: &'a BTreeSet<Id<GNode>>,
    /// The byte +80: a hit found a node with the flag F. `abort` (slot 21, 0x67d370) gives it.
    found: bool,
    /// The e nodes with the flag of the walk (+8)
    walked_e: BTreeSet<Id<ENode>>,
    /// The d nodes with the flag C (the copy at +32 of the flag +20680 of the subdiagram), which `d_hit` gives to
    /// `direction_irrelevant`
    sympatt: &'a BTreeSet<Id<DNode>>,
}

impl QueryWalk<'_> {
    /// `DCM2_lc_query_dep_data::set_hit(g)` (0x66d3d0, also `g_hit`): a node with the flag F sets the byte +80 and
    /// gives `false`. Each other node gives `true`. O(log n).
    fn flag_hit(&mut self, g: Id<GNode>) -> bool {
        if self.flag.contains(&g) {
            self.found = true;
            return false;
        }
        true
    }
}

/// The slots of `DCM2_lc_query_dep_data` (vtable 0xde73a0).
///
/// The walks of `x2_comsol_polygon` call only `g_hit` and `d_hit` (measured with `gdb`). The other slots come from
/// the decompiled code and the disassembly.
impl LcVisitor for QueryWalk<'_> {
    fn walked(&mut self) -> &mut BTreeSet<Id<GNode>> {
        &mut self.walked
    }
    fn walked_e(&mut self) -> &mut BTreeSet<Id<ENode>> {
        &mut self.walked_e
    }
    /// `DCM2_lc_dep_data::e_hit` (0x67d300, `mov eax, 1`, slot 6 of the vtable 0xde7390 read from the relocations of
    /// the file)
    fn e_hit<F: Application>(&mut self, _s: &System<F>, _e: Id<ENode>) -> bool {
        true
    }
    fn abort(&self) -> bool {
        self.found
    }
    fn g_hit<F: Application>(&mut self, _s: &System<F>, g: Id<GNode>) -> bool {
        self.flag_hit(g)
    }
    fn d_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> bool {
        s.lq_d_hit(self, h)
    }
    /// The base `DCM2_all_connected_data::r_hit` (0x269af0): `true` for an active radius bond (+52 is 0)
    fn r_hit<F: Application>(&mut self, s: &System<F>, h: Id<RadiusBond>) -> bool {
        !s.radius_bonds[h].passive
    }
    /// `DCM2_lc_dep_data::child_hit` (0x67d2e0, `mov eax, 1`)
    fn child_hit<F: Application>(&mut self, _s: &System<F>, _c: Id<GNode>) -> bool {
        true
    }
    /// `DCM2_lc_dep_data::parent_hit` (0x67d2d0, `mov eax, 1`)
    fn parent_hit<F: Application>(&mut self, _s: &System<F>, _parent: Id<GNode>) -> bool {
        true
    }
    /// `DCM2_lc_dep_data::computing_object_hit` (0x67d2f0, `mov eax, 1`)
    fn computing_object_hit<F: Application>(&mut self, _s: &System<F>, _g: Id<GNode>) -> bool {
        true
    }
    /// Slot 9 (`set_hit`) is 0x66d3d0, the function of `g_hit` (the vtable 0xde73a0 at +72)
    fn set_hit<F: Application>(&mut self, s: &System<F>, set: Id<GNode>) -> bool {
        self.g_hit(s, set)
    }
    /// `DCM2_lc_dep_data::renormalised_bond_hit` (0x66d3a0): the node of the first bond (+120, then +8 and +24) of
    /// the partner (slot 162) of the renormalised d node (+56) of the bond
    fn renormalised_bond_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> Option<Id<GNode>> {
        let partner = s.split_nodes.renormalised[&s.bonds[h].d_node].partner;
        Some(s.bonds[s.d_nodes[partner].bonds[0]].g_node)
    }
    /// `DCM2_lc_dep_data::renormalised_radius_hit` (0x67d340, slot 15 of the vtable 0xde73a0, read with `gdb`): 1
    fn renormalised_radius_hit<F: Application>(&mut self, s: &System<F>, r: Id<RNode>) -> bool {
        let _ = (s, r);
        true
    }
    /// `DCM2_lc_query_dep_data::hes_hit` (0x66ebc0): an equal size with the flag F sets the byte +80 and gives
    /// `false`. Else the result is `true` if the hes node is the defining hes node of the size, or the size has no
    /// defining hes node, and the size is under-defined (13), has the status 12, is unmovable (slot 94), or is
    /// `lc_fixed`.
    fn hes_hit<F: Application>(&mut self, s: &System<F>, size: Id<GNode>, d: Id<DNode>) -> bool {
        if !self.flag_hit(size) {
            return false;
        }
        let defining = s.equal_size_defining(size);
        (defining.is_none() || defining == Some(d)) && s.lc_support_like(size)
    }
    /// `DCM2_lc_dep_data::leaving_equal_size` (0x66d420): `true` if the d node of the hes node does not define its
    /// equal size (`defining_equal_size`, 0xb864e0)
    fn leaving_equal_size<F: Application>(&mut self, s: &System<F>, d: Id<DNode>) -> bool {
        !s.lc_defining_equal_size(d)
    }
    /// `DCM2_lc_dep_data::variable_v_hit` (0x67d310, `mov eax, 1`)
    fn variable_v_hit<F: Application>(&mut self, _s: &System<F>, _owner: VNode, _v: Id<GNode>) -> bool {
        true
    }
    /// `DCM2_lc_dep_data::v_hit` (0x67d320, `mov eax, 1`)
    fn v_hit<F: Application>(&mut self, _s: &System<F>, _v: Id<GNode>, _cf: LcCf) -> bool {
        true
    }
}

impl<F: Application> System<F> {
    /// `DCM2_lc_sub_dependants::build(g, v, d, fixed, A, g', v', d', fixed', C, global)` (0x671b30) of the stacks
    /// `input`, with the flag A (+17416) of `lc`. The result is the four new stacks for `process`. O(n·(n + b)) in
    /// the nodes and the bonds, because each query walk can visit the graph.
    ///
    /// 1. The flag F goes onto each node of the g stack (from the top) that has the flag A, a type bit of
    ///    0x4000380, a split child (`child(0)`), or a split parent (slot 48), and onto each fixed support.
    /// 2. For each g node from the top, then each fixed support from the top: a g node with bit 13 of +488 first
    ///    puts each of its chains (+248) that is not on the stack of the sub-dependants onto that stack, in the
    ///    sequence of the chains. Then a node with the flag F goes onto the
    ///    related new stack. An equal size (slot 267) that is not an external equal distance (slot 149) goes onto a
    ///    local stack. Each other node gets a query walk ([`Self::lc_query`]). With a find, the node goes onto the
    ///    related new stack and gets the flag F. Else the node goes onto the stack of the sub-dependants
    ///    ([`Self::lc_push_sub_dependant`]).
    /// 3. Each v node from the top goes onto the new v stack, and each d node from the top onto the new d stack,
    ///    unless one of its two ends is on the stack of the sub-dependants. For a d node, slot 65
    ///    (`actual_d_node`, 0x287640) gives the node itself, and the slots 67 and 69 (0xb85430, `xor eax, eax`) give
    ///    null, for the three d node classes of the stacks (measured with `gdb`). The equal size test of the v nodes
    ///    (slot 77, then slot 149 of the size): a d node whose size is a size of the application stays off the new v
    ///    stack also if that size is on the stack of the sub-dependants. Slot 149 of `DCM2_equal_dist` is the base
    ///    0x277400, thus a d node of such a size goes to the push. For an r node, slot 65 gives null and slot 67 (`actual_r_node`,
    ///    0x93de10) gives the node itself (read from the vtables of the file), thus the r node goes onto the new v
    ///    stack unless the g node of its radius bond (+120) is on the stack of the sub-dependants. For an e node, the
    ///    slots 65 and 67 give null and slot 69 (`actual_e_node`) gives the node itself: the e node goes onto the new v
    ///    stack unless the g node of one of its terms (the stack +240, also the passive terms) is on the stack of the
    ///    sub-dependants (decompiled lines 715 thru 731).
    /// 4. Each equal size from the top of the local stack goes onto the new g stack, if it has no defining hes node
    ///    (`DCM2_equal_size::defining`, 0x487770), or if an end of the d node of that hes node has the flag F. Else it
    ///    gets the flag +1056 and goes onto the stack of the sub-dependants.
    ///
    /// # Panics
    ///
    /// Where [`Self::lc_push_sub_dependant`] and the query walk panic.
    pub(crate) fn lc_build(&self, lc: &mut LastChance, input: &LcStacks) -> LcStacks {
        let mut flag = BTreeSet::new();
        for &g in input.g.iter().rev() {
            let split = self.split_child(g).is_some() || self.split_parent(g).is_some();
            if lc.g_flagged(g) || self.geometry(g).type_bit & BUILD_TYPE_BITS != 0 || split {
                flag.insert(g);
            }
        }
        flag.extend(input.fixed.iter().copied());
        let mut out = LcStacks::default();
        let mut sizes = Vec::new();
        let count = input.g.len();
        for i in 0..count + input.fixed.len() {
            let fixed = i >= count;
            let g = if fixed {
                input.fixed[input.fixed.len() - 1 - (i - count)]
            } else {
                input.g[count - 1 - i]
            };
            if !fixed && self.g_nodes[g].flags & CHAINS_BIT != 0 {
                // The decompiled lines 292 thru 345: each chain (+248, for `nchains`) with no flag +1056 gets the flag
                // and goes onto the stack of the sub-dependants. Then the node continues.
                for &chain in &self.g_nodes[g].chains {
                    if !lc.sub_dependants.contains(&chain) {
                        lc.sub_dependants.push(chain);
                    }
                }
            }
            let found = if flag.contains(&g) {
                true
            } else if self.lc_equal_size_slot(g).is_some() && !self.lc_external_equal_dist(g) {
                sizes.push(g);
                continue;
            } else if self.lc_query(g, &flag, &lc.sympatt) {
                flag.insert(g);
                true
            } else {
                false
            };
            if !found {
                self.lc_push_sub_dependant(lc, g);
                continue;
            }
            if fixed {
                out.fixed.push(g);
            } else {
                out.g.push(g);
            }
        }
        let on_sub = |d: Id<DNode>| {
            self.d_nodes[d]
                .bonds
                .iter()
                .any(|&h| lc.sub_dependants.contains(&self.bonds[h].g_node))
        };
        // A d node whose equal size (slot 77) is a size of the application (slot 149) also stays off the new stack if
        // that size is on the stack of the sub-dependants (decompiled lines 703 thru 767).
        let external_on_sub = |d: Id<DNode>| {
            self.equal_size_of_d(d)
                .is_some_and(|size| self.lc_external_equal_dist(size) && lc.sub_dependants.contains(&size))
        };
        let v_on_sub = |v: VRecord| match v {
            VRecord::V(VNode::D(d)) => on_sub(d) || external_on_sub(d),
            VRecord::V(VNode::R(r)) => lc
                .sub_dependants
                .contains(&self.radius_bonds[self.r_nodes[r].bond].g_node),
            VRecord::E(e) => self.e_nodes[e]
                .terms
                .iter()
                .any(|t| lc.sub_dependants.contains(&t.variable)),
        };
        out.v.extend(input.v.iter().rev().copied().filter(|&v| !v_on_sub(v)));
        out.d.extend(input.d.iter().rev().copied().filter(|&d| !on_sub(d)));
        while let Some(size) = sizes.pop() {
            let to_g = self.equal_size_defining(size).is_none_or(|d| {
                self.d_nodes[d]
                    .bonds
                    .iter()
                    .any(|&h| flag.contains(&self.bonds[h].g_node))
            });
            if to_g {
                out.g.push(size);
            } else {
                // The size gets the flag +1056 and goes onto the stack of the sub-dependants, with no test of the
                // flag (0x6722dd).
                lc.sub_dependants.push(size);
            }
        }
        out
    }

    /// The node `g` of `build` with no dependency (decompiled lines 540 thru 637): `g` gets the flag +1056 of the
    /// sub-dependants and goes onto their stack ([`LastChance::sub_dependants`]). O(n) in the stack.
    ///
    /// Then a computing object (+304) of `g` with no flag +1056 for which `DCM2_g_node_util::computed_already`
    /// (0x603ad0, [`Self::lc_computed_already`]) gives a node also goes onto the stack with the flag. The original
    /// pushes the object, not the result of `computed_already`.
    ///
    /// Measured with `gdb` in the CAD sessions 10967 and 11604: `computed_already` gives the object (a split marker,
    /// the type 23) in the original and in the port, and the records of each `compute` agree. In the CAD session
    /// 4201, the object is a numeric node (vtable 0xdb3f90), and the records of the seven `compute` entries and the
    /// code 3 of each `execute` agree.
    fn lc_push_sub_dependant(&self, lc: &mut LastChance, g: Id<GNode>) {
        if !lc.sub_dependants.contains(&g) {
            lc.sub_dependants.push(g);
        }
        if let Some(object) = self.g_nodes[g].computing_object
            && !lc.sub_dependants.contains(&object)
            && self.lc_computed_already(lc, object).is_some()
        {
            lc.sub_dependants.push(object);
        }
    }

    /// `DCM2_g_node_util::computed_already(g)` (0x603ad0): `g` if it has the flag of the computed nodes (the flag of
    /// +3112 of the system of slot 28, [`crate::system::Partition::computed`]). Else the first node with the flag of
    /// `stack_identicals(g, null, 0)` (0x5fc540), from the top of the stack, or `None`. O(n + b) in the identicals.
    ///
    /// # Panics
    ///
    /// Out of the two walks that make the flag: the original reads the null flag.
    fn lc_computed_already(&self, lc: &LastChance, g: Id<GNode>) -> Option<Id<GNode>> {
        let p = lc.sub.partition.expect("the last chance has its partition");
        let computed = self.partitions[p]
            .computed
            .as_ref()
            .expect("computed_already (0x603ad0) reads the flag +3112, which do_the_compute makes");
        if computed.contains(&g) {
            return Some(g);
        }
        self.stack_identicals(g)
            .into_iter()
            .rev()
            .find(|n| computed.contains(n))
    }

    /// Slot 149 (`external_equal_dist`) of a g node: the base (0x277400) gives null, also for `DCM2_equal_dist`
    /// (measured with `gdb` in the vtable). Only a `DCM2_external_equal_dist` (a size of the application, the
    /// geometry type 11) gives itself ([`Self::is_external_equal_dist`]). O(1).
    ///
    /// Measured with `gdb` in the `wide` model of the seed 7535: the first `compute` (0x678490) of the last chance
    /// has the size of the application in the g record 0, before the line and the three points, because `build`
    /// keeps it in the sequence of the g stack.
    fn lc_external_equal_dist(&self, g: Id<GNode>) -> bool {
        self.is_external_equal_dist(g)
    }

    /// The query walk of `build` from `g` (decompiled lines 435 thru 448): `DCM2_g_node_util::all_connected(g,
    /// visitor, null, true, true)` with a new `DCM2_lc_query_dep_data`. The result is the byte +80 of the visitor:
    /// `true` if the walk found a node with the flag F (`flag`). The flag of the walk is local to the walk. O(n + b)
    /// in the nodes and the bonds of the walk.
    pub(super) fn lc_query(&self, g: Id<GNode>, flag: &BTreeSet<Id<GNode>>, sympatt: &BTreeSet<Id<DNode>>) -> bool {
        let mut w = QueryWalk {
            walked: BTreeSet::new(),
            flag,
            found: false,
            walked_e: BTreeSet::new(),
            sympatt,
        };
        self.lc_next(&mut w, g, None);
        w.found
    }

    /// `DCM2_lc_query_dep_data::d_hit(h)` (0x675960). The result is `true` if the walk goes to the node of the other
    /// bond. O(log n).
    ///
    /// 1. A node of the two bonds with bit 14 of +488, or a d node that a directed d node replaces (`replaced_by`,
    ///    +272), gives `false`.
    /// 2. A d node that is not renormalised (slot 82) gets the direction test. Slot 106 (`passive`) is the base
    ///    function for each d node class of the port. Two passive bonds need `double_passive_allowed(h, false)`. Else
    ///    `direction_irrelevant(h, C, true)` or the direction −1 of `d_towards_this` goes on.
    /// 3. An other node with the flag F sets the byte +80 and gives `false`.
    /// 4. The other node must be under-defined (13), have the status 12, be unmovable (slot 94), or be `lc_fixed`.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633): the d node 25 from the node 4 to the node 10 gives 0
    /// with no find, because the direction test comes before the test of the flag F.
    ///
    /// A d node with a variable (+128) skips the direction test with two active bonds (LABEL_9), and with one passive
    /// bond if its variable is an inequality variable (LABEL_11, `inequality_variable`, 0xb7e380). Measured with `gdb`
    /// in the ineq session 690 (size 12): the point 11 of a distance whose variable has a RIGID_LINEAR_INEQUALITY is a
    /// g record of the first `compute` of the last chance after `DCM_add_dv`. Without the inequality test, the port
    /// put the point onto the stack of the sub-dependants, and the subdiagram had two unknowns less. The function reads
    /// the slots 82 and 106 of the d node, which are the base functions for each class except the renormalised d node
    /// (read from the vtables of the file), and no slot 119, 122, or 279.
    fn lq_d_hit(&self, w: &mut QueryWalk<'_>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let replaced = matches!(self.d_nodes[d].directed_class, Some(DirectedClass::Original { .. }));
        if self.g_nodes[this].flags & NO_LC_BOND != 0 || self.g_nodes[other].flags & NO_LC_BOND != 0 || replaced {
            return false;
        }
        if !self.d_directed(d) {
            let [first, second] = self.d_nodes[d].bonds;
            let (p1, p2) = (self.bonds[first].passive, self.bonds[second].passive);
            if p1 && p2 {
                if !self.lc_double_passive_allowed(h, false) {
                    return false;
                }
            } else {
                // LABEL_9 and LABEL_11: two active bonds with a variable, or one passive bond with an inequality
                // variable, skip the direction test.
                let skip = match self.v_variable_g(VNode::D(d)) {
                    Some(v) => (!p1 && !p2) || self.inequality_variable(v),
                    None => false,
                };
                if !skip && !self.lc_direction_irrelevant(h, w.sympatt, true) && self.d_towards_this(h) != -1 {
                    return false;
                }
            }
        }
        if !w.flag_hit(other) {
            return false;
        }
        self.lc_support_like(other)
    }
}
