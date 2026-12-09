//! `DCM2_last_chance_subdiag::set_increm(incremental)` (0x677ed0) and the walk of its visitor
//! `DCM2_lc_get_dep_data` (vtable 0xde72d0).
//!
//! `compute` (0x678490) calls `set_increm` after a solve of the subdiagram that satisfies each v record. The function
//! collects the members and the nodes that depend on them, and gives these nodes the incremental bits of the g node
//! flag word +488: bit 0 (`set_incremental`, 0x67d1e0) and bit 6 (`set_temp_incremental`, 0x67d1f0).
//!
//! The slots of `DCM2_lc_get_dep_data` (read from the vtable 0xde72d0 of the file): `g_hit` (slot 3, 0x66da50),
//! `d_hit` (slot 4, `DCM2_lc_dep_data::d_hit`, 0x675b20), `r_hit` (slot 5, the base 0x269af0), `parent_hit` (slot 10,
//! 0x67d2d0, gives 1), `child_hit` (slot 11, 0x67d2e0, gives 1), `renormalised_bond_hit` (slot 12, 0x66d3a0), slot 13
//! (0x269b00, gives 0), `computing_object_hit` (slot 14, 0x67d2f0, gives 1), `hes_hit` (slot 16, 0x66dbb0),
//! `leaving_equal_size` (slot 17, 0x66d420), `exit_function` (slot 20, the base 0x269b20), `abort` (slot 21, the base
//! 0x269aa0, gives 0), and `flag_equal_size` (slot 22, 0x67d360, gives 0).

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::LastChance;
use super::dependants::{LcCf, LcVisitor, NO_LC_BOND};
use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::directed::DirectedClass;
use crate::system::e_node::ENode;
use crate::system::nodes::{Bond, DNode, GNode, RNode, RadiusBond, VNode};

/// The type bits that are not a geometry (0xA703800)
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// Bit 0 of the g node flag word +488: `DCM2_g_node::set_incremental` (0x67d1e0)
const INCREMENTAL: u32 = 1;
/// Bit 6 of the g node flag word +488: `DCM2_g_node::set_temp_incremental` (0x67d1f0)
const TEMP_INCREMENTAL: u32 = 0x40;

/// The visitor `DCM2_lc_get_dep_data` of one walk of `set_increm` (decompiled lines 77 thru 93). Each field gives
/// its offset in the object.
struct GetDepWalk<'a> {
    /// The g nodes with the flag of the walk (+8). Each walk has a new flag.
    walked: BTreeSet<Id<GNode>>,
    /// The stack of `set_increm` (the pointer +56): the last item is the top
    stack: &'a mut Vec<Id<GNode>>,
    /// The nodes with the flag `fl_d` of `set_increm` (the copy at +64, with the bit at +72)
    fl_d: &'a mut BTreeSet<Id<GNode>>,
    /// The e nodes with the flag of the walk (+8)
    walked_e: BTreeSet<Id<ENode>>,
    /// The d nodes with the flag C (the copy at +32 of the flag +20680 of the subdiagram), which `d_hit` gives to
    /// `direction_irrelevant`
    sympatt: &'a BTreeSet<Id<DNode>>,
}

impl GetDepWalk<'_> {
    /// The push of `g_hit` and `hes_hit`: `g` goes onto the stack (+56) and gets the flag `fl_d`. O(log n).
    fn push(&mut self, g: Id<GNode>) {
        self.stack.push(g);
        self.fl_d.insert(g);
    }
}

/// The slots of `DCM2_lc_get_dep_data` (vtable 0xde72d0).
impl LcVisitor for GetDepWalk<'_> {
    fn walked(&mut self) -> &mut BTreeSet<Id<GNode>> {
        &mut self.walked
    }
    fn walked_e(&mut self) -> &mut BTreeSet<Id<ENode>> {
        &mut self.walked_e
    }
    /// `DCM2_lc_dep_data::e_hit` (0x67d300, `mov eax, 1`, slot 6 of the vtable 0xde72c0 read from the relocations of
    /// the file)
    fn e_hit<F: Application>(&mut self, _s: &System<F>, _e: Id<ENode>) -> bool {
        true
    }
    fn abort(&self) -> bool {
        false
    }
    /// `DCM2_lc_get_dep_data::g_hit(g)` (0x66da50): a node with the flag `fl_d` gives `false`. Each other node goes
    /// onto the stack with the flag, and gives `true`.
    fn g_hit<F: Application>(&mut self, _s: &System<F>, g: Id<GNode>) -> bool {
        if self.fl_d.contains(&g) {
            return false;
        }
        self.push(g);
        true
    }
    fn d_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> bool {
        s.lg_d_hit(h, self.sympatt)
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
    /// `DCM2_lc_dep_data::set_hit` (0x67d330, slot 9 of the vtable 0xde72d0): 1
    fn set_hit<F: Application>(&mut self, _s: &System<F>, _set: Id<GNode>) -> bool {
        true
    }
    /// `DCM2_lc_dep_data::renormalised_bond_hit` (0x66d3a0): the node of the first bond (+120, then +8 and +24) of
    /// the partner (slot 162) of the renormalised d node (+56) of the bond
    fn renormalised_bond_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> Option<Id<GNode>> {
        let partner = s.split_nodes.renormalised[&s.bonds[h].d_node].partner;
        Some(s.bonds[s.d_nodes[partner].bonds[0]].g_node)
    }
    /// `DCM2_lc_dep_data::renormalised_radius_hit` (0x67d340, slot 15 of the vtable 0xde72d0, read with `gdb`): 1
    fn renormalised_radius_hit<F: Application>(&mut self, s: &System<F>, r: Id<RNode>) -> bool {
        let _ = (s, r);
        true
    }
    /// `DCM2_lc_get_dep_data::hes_hit` (0x66dbb0): an equal size with the flag `fl_d` gives `false`. A size whose
    /// defining hes node (`DCM2_equal_size::defining`, 0x487770) is not this hes node also gives `false`. Each other
    /// size gets the flag, goes onto the stack, and gives `true`.
    fn hes_hit<F: Application>(&mut self, s: &System<F>, size: Id<GNode>, d: Id<DNode>) -> bool {
        if self.fl_d.contains(&size) {
            return false;
        }
        if s.equal_size_defining(size).is_some_and(|defining| defining != d) {
            return false;
        }
        self.push(size);
        true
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
    /// `DCM2_last_chance_subdiag::set_increm(incremental)` (0x677ed0). O(n·(n + b)) in the nodes and the bonds,
    /// because each walk can visit the graph.
    ///
    /// 1. Each member of the stack +24944, from the top, that is not an equal size (slot 267) gets a walk
    ///    (`DCM2_g_node_util::all_connected(g, visitor, null, true, true)`, 0x60cc00). Each walk has a new walk flag,
    ///    but the flag `fl_d` and the stack of the walks stay. Thus a node goes onto the stack only one time. Then
    ///    each member loses `fl_d`.
    /// 2. `geometry` is `true` if a node of the stack has a geometry with none of the type bits 0xA703800 and with
    ///    bit 0 of the geometry +372 clear (`DCM2_geometry::flag(0)`, 0x5c8b90).
    /// 3. For each node of the stack from the top: with `geometry`, or with `incremental` and no flag `fl_d`, the
    ///    node gets bit 0 of +488 and the flag `fli`, and its computing object (+304) gets the same. Else a node with
    ///    `fl_d` (a node that is not a member) gets bit 6 of +488.
    /// 4. For each node of the resolved list of the root, from the head, that is a split marker (slot 50): the
    ///    marker gets bit 0 if `child1` (slot 374) or `child2` (slot 375) has the flag `fli` or is in a set with
    ///    `fli` (`apply_property_to_marker_if_child_flagged`, 0x66d4a0). Then a second walk of the list gives bit 6
    ///    for the flag `fl_d` (0x66d440).
    ///
    /// # Panics
    ///
    /// Where the walk panics.
    pub(super) fn lc_set_increm(&mut self, lc: &LastChance, incremental: bool) {
        let mut stack = Vec::new();
        let mut fl_d = BTreeSet::new();
        for &g in lc.member_stack.iter().rev() {
            if self.lc_equal_size_slot(g).is_some() {
                continue;
            }
            let mut walk = GetDepWalk {
                walked: BTreeSet::new(),
                stack: &mut stack,
                fl_d: &mut fl_d,
                walked_e: BTreeSet::new(),
                sympatt: &lc.sympatt,
            };
            self.lc_next(&mut walk, g, None);
        }
        for g in &lc.member_stack {
            fl_d.remove(g);
        }
        let geometry = stack.iter().any(|&g| {
            let geometry = self.geometry(g);
            geometry.type_bit & NOT_GEOMETRY_BITS == 0 && geometry.flags_372 & 1 == 0
        });
        let mut fli = BTreeSet::new();
        for &g in stack.iter().rev() {
            let dependant = fl_d.contains(&g);
            if geometry || (incremental && !dependant) {
                self.g_nodes[g].flags |= INCREMENTAL;
                fli.insert(g);
                if let Some(object) = self.g_nodes[g].computing_object {
                    self.g_nodes[object].flags |= INCREMENTAL;
                    fli.insert(object);
                }
            } else if dependant {
                self.g_nodes[g].flags |= TEMP_INCREMENTAL;
            }
        }
        let list = self.partitions[self.partition_of(lc.root)].resolved;
        let markers: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, list)
            .into_iter()
            .filter(|&g| self.lc_split_marker(g))
            .collect();
        for (flag, bit) in [(&fli, INCREMENTAL), (&fl_d, TEMP_INCREMENTAL)] {
            for &marker in &markers {
                let flagged = |c: Option<Id<GNode>>| {
                    c.is_some_and(|c| flag.contains(&c) || self.my_set(c).is_some_and(|set| flag.contains(&set)))
                };
                let [child1, child2] = self.lc_marker_children(marker);
                if flagged(child1) || flagged(child2) {
                    self.g_nodes[marker].flags |= bit;
                }
            }
        }
    }

    /// The slots 374 (`child1`) and 375 (`child2`) of a split marker. A two-point marker gives the child of the
    /// first node (+552) if the byte +568 is set (0x9b4a80), and the child of the second node (+560) if the byte +569
    /// is set (0x9b4aa0). A one-point marker gives its child (+544, 0x9b4a20) and null (0x9b4a30). O(log n).
    fn lc_marker_children(&self, marker: Id<GNode>) -> [Option<Id<GNode>>; 2] {
        if let Some(m) = self.split_nodes.markers.get(&marker) {
            return [m.split_a.then_some(m.a), m.split_b.then_some(m.b)];
        }
        [Some(self.split_nodes.one_point_markers[&marker].child), None]
    }

    /// `DCM2_lc_dep_data::d_hit(h)` (0x675b20) of the walk of `set_increm`. The result is `true` if the walk goes to
    /// the node of the other bond. O(1).
    ///
    /// 1. Two bonds with the same passive state (+52) and a d node with a variable (+128) give `true`.
    /// 2. A node of the two bonds with bit 14 of +488, or a d node that a directed d node replaces (`replaced_by`,
    ///    +272), gives `false`.
    /// 3. A renormalised d node (slot 82) gives `true`.
    /// 4. Slot 106 (`passive`) is the base function for each d node class of the port. Two passive bonds give
    ///    `double_passive_allowed(h, false)`. Two active bonds with a variable give `true`. One passive bond with an
    ///    inequality variable gives `true`. Else `direction_irrelevant(h, C, false)` gives `true`, or the direction −1
    ///    of `d_towards_this` gives `true`.
    ///
    /// The function reads the slots 82 and 106 of the d node, which are the base functions for each class except the
    /// renormalised d node (read from the vtables of the file).
    fn lg_d_hit(&self, h: Id<Bond>, sympatt: &BTreeSet<Id<DNode>>) -> bool {
        let d = self.bonds[h].d_node;
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let variable = self.v_variable_g(VNode::D(d)).is_some();
        if variable && self.bonds[h].passive == self.bonds[pair].passive {
            return true;
        }
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let replaced = matches!(self.d_nodes[d].directed_class, Some(DirectedClass::Original { .. }));
        if self.g_nodes[this].flags & NO_LC_BOND != 0 || self.g_nodes[other].flags & NO_LC_BOND != 0 || replaced {
            return false;
        }
        if self.d_directed(d) {
            return true;
        }
        let [first, second] = self.d_nodes[d].bonds;
        let (p1, p2) = (self.bonds[first].passive, self.bonds[second].passive);
        if p1 && p2 {
            return self.lc_double_passive_allowed(h, false);
        }
        // LABEL_11 and LABEL_17: two active bonds with a variable, or one passive bond with an inequality variable.
        if let Some(v) = self.v_variable_g(VNode::D(d))
            && ((!p1 && !p2) || self.inequality_variable(v))
        {
            return true;
        }
        self.lc_direction_irrelevant(h, sympatt, false) || self.d_towards_this(h) == -1
    }
}
