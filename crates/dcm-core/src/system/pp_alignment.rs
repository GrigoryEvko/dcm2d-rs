//! The pp alignment handler of the prune: `DCM2_pp_alignment_handler` (constructor 0x85c050, task B.5, part v).
//!
//! `prune_overconstrained` (0x644410) makes one handler at its start (0x644664) and writes it into the partition +2544
//! (0x644670). The handler gives each g node an alignment class (g node +164, [`GNode::pp_class`]): the class number
//! (a multiple of 4) and the rotation in the class (the two low bits, in quarter turns). The PARALLEL and the
//! PERPENDICULAR d nodes (`pp_alignment_type`) connect the classes:
//!
//! 1. `alignment_specified_stage` (0x85cca0, decompiled line 682 of the prune) clears the classes of the unknown list
//!    and of the resolved list. Then it spreads a new class from each d node with a specified alignment
//!    (`propagate`, 0x85c0c0).
//! 2. `free_stage` (0x85de10, decompiled line 1610) gives a class to the ends of each d node with no specified
//!    alignment (`do_free_bonds`, 0x85d6f0). Then `set_roots` (0x85c890) writes the circle root of each such d node
//!    from the rotations of its two ends, and sets the root lock (dimension flag 0x00800000).
//!
//! The handler keeps a `DCM2_flagged_nodes` list (+16) of the d nodes that contradict their classes
//! (the field `flagged` of the handler). The pushes are in `propagate` (0x85c1d3), `set_end_classes` (0x85c6ea),
//! `add_one` (0x85d4f9), `add_constraint` (0x85d5b0), and `flag_OD_loops` (0x85d34b). `free_stage` makes each flagged
//! d node not resolvable at its end. The generated `matrix` models reach the pushes of `propagate` and `add_one`
//! (task C.1og). The merge of two classes in `set_end_classes` (with `invade`) has a port: the generated models with
//! linear patterns get it. `do_aligned_bonds` (0x85c560) and `process_OD` (0x85cbf0) get no call.
//! `process_new_constraint` (0x85d640) gets calls from `DCM2_d_node::initialise` (return address 0x414844) during the
//! prune, but none reaches `set_end_classes` or a push.
//!
//! The measured runs of the bodies (after the test of the pp counter, global data +172): 2 in `p4_linear_pattern`, 1 in
//! `x2_comsol_params`, 4 in `points`, 9 in `mirror`, 13 in `circles`, and 10 in `pattern`, for each of the two stages.
//! The writers of the pp counter in `mirror` are the two increments of `preprocess_pp_aligned` (0x85baf9) before each
//! prune with a body run.
//!
//! The sequence of the root writes of `set_roots` (creation number, type, and root) of the port agrees with the
//! original: all 2 of `p4_linear_pattern`, all 6 of `params`, and all 14 of `points`. The port stops early in
//! `circles`, `mirror`, and `pattern` (a panic of a different task), and its 14, 3, and 3 writes agree with the first
//! writes of the original. Each root write of the original also writes the root into +244 (no lock holds a different
//! value). Two of them change a root: the creation number 203 of `mirror` and 23 of `params` (3 to 1).
//!
//! Measured, `set_end_classes` runs only with one end in a class (86 calls), the insertion sort gets at most 6 d nodes,
//! and `unsatisfiedness` gets 141 calls (4 in `params`, 20 in `mirror`, and 117 in `pattern`).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};

/// The bit of d node +296 for an identity (`DCM2_d_node_util::ellipse_ellipse_coi` reads it).
const D_IDENTITY: u32 = 1;
/// The bit of d node +296 for a d node between two fixed geometries (`count_as_alignment_specified` reads it).
const D_BETWEEN_FIXED: u32 = 2;
/// The bits 0x40 (alignment specified) and 0x80 (alignment locked) of the dimension flags.
const SPECIFIED_AND_LOCKED: u32 = flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED;
/// The type bits of a set geometry (0x4000380): a node with a member list (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;
/// The bit 0x8000 of the g node flags (+488): the node is pre-resolved (`set_not_resolvable` reads it)
const PRE_RESOLVED: u32 = 0x8000;
/// The status 2 (`NOT_RESOLVABLE`) of slot 29
const NOT_RESOLVABLE: i32 = 2;
/// The maximum count of d nodes that `do_free_bonds` orders with the insertion sort (0x118 bytes, at 0x85d8a2).
const INSERTION_SORT_LIMIT: usize = 35;

/// The handler of the prune: the fields of `DCM2_pp_alignment_handler` that the port keeps.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct PpAlignmentHandler {
    /// The byte +0: `alignment_specified_stage` writes 1. `process_new_constraint` acts only with it.
    pub(crate) specified_stage: bool,
    /// The class counter (+4): each new class gets the counter plus 4
    pub(crate) counter: i32,
    /// The `DCM2_flagged_nodes` list (+16): the d nodes in the sequence of their pushes. The stack of the list has
    /// its top at the last push, and the readers (`free_stage`) read it from the top.
    pub(crate) flagged: Vec<Id<DNode>>,
}

impl PpAlignmentHandler {
    /// `DCM2_flagged_nodes_base::push(d)` (0x500660) of the list +16: the d node goes onto the list if it has no flag
    /// of the list. The result is `true` for a new item. O(n) in the list.
    pub(crate) fn push(&mut self, d: Id<DNode>) -> bool {
        if self.flagged.contains(&d) {
            return false;
        }
        self.flagged.push(d);
        true
    }
}

/// Panic for a branch of the handler that no recorded scenario reaches (task B.5, part v).
fn not_measured(branch: &str, address: u32) -> ! {
    panic!("{branch} of DCM2_pp_alignment_handler ({address:#x}) comes with task B.5 (part v)")
}

/// The four d node lists that the stages walk, in their order: +104, +144, +120, and +128.
fn stage_lists(q: &Partition) -> [Id<NodeList<DNode>>; 4] {
    [
        q.dimensions,
        q.system_dimensions,
        q.pre_res_dimensions,
        q.pre_res_system_dimensions,
    ]
}

/// Return the root of the difference of two rotations: `(r2 − r1) mod 4`, with 1 for 0 and 1 (0x85c97e to 0x85c99e
/// of `set_roots`). O(1).
const fn rotation_root(r1: i32, r2: i32) -> i32 {
    let mut r = (r2 & 3) - (r1 & 3);
    if r < 0 {
        r += 4;
    }
    if r == 2 || r == 3 { r } else { 1 }
}

impl<F: Application> System<F> {
    /// Run `f` with the pp alignment handler of the running prune of the partition `p` (+2544, [`Partition::pp_handler`]).
    /// O(1) plus `f`.
    ///
    /// # Panics
    ///
    /// Outside `prune_overconstrained` (the partition has no handler), and if `f` asks for the handler again.
    pub(crate) fn with_pp_handler<R>(
        &mut self,
        p: Id<Partition>,
        f: impl FnOnce(&mut Self, &mut PpAlignmentHandler) -> R,
    ) -> R {
        let mut handler = self.partitions[p]
            .pp_handler
            .take()
            .expect("the running prune_overconstrained has its pp alignment handler (partition +2544)");
        let result = f(self, &mut handler);
        self.partitions[p].pp_handler = Some(handler);
        result
    }

    /// The g nodes of the two ends of a d node. O(1).
    fn pp_ends(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// `DCM2_d_node_util::ellipse_ellipse_coi(d)` (0x417310): `true` for an identity (+296 bit 0) with an ellipse at
    /// its first end. O(1).
    pub(crate) fn ellipse_ellipse_coi(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d].flags & D_IDENTITY != 0 && self.geometry(self.pp_ends(d)[0]).kind == GeometryKind::ELLIPSE
    }

    /// `DCM2_d_node_util::pp_alignment_type(d)` (0x417290): `true` for a PARALLEL (4), a PERPENDICULAR (5), and an
    /// identity with an ellipse at its first end. O(1).
    pub(crate) fn pp_alignment_type(&self, d: Id<DNode>) -> bool {
        matches!(self.d_nodes[d].kind.0, 4 | 5) || self.ellipse_ellipse_coi(d)
    }

    /// `DCM2_d_node_util::count_as_alignment_specified(d)` (0x4172e0): `true` if the dimension flag 0x40 (alignment
    /// specified) is set, or if the d node is between two fixed geometries (+296 bit 1). O(1).
    pub(crate) fn count_as_alignment_specified(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        node.data.flags & flags::ALIGNMENT_SPECIFIED != 0 || node.flags & D_BETWEEN_FIXED != 0
    }

    /// `rotated_by_d_node(a, d, second)` (0x85ae20, read in the disassembly): the rotation of the other end of `d` if
    /// one end has the rotation `a`. `second` is `true` if the end with `a` is the second end. O(1).
    ///
    /// With the flags 0x40 and 0x80 of the dimension data, the measured side (0x10) gives the step. Else the circle
    /// root (+244) gives it. A PARALLEL and an identity of an ellipse step by 0 or 2, the other types by 1 or 3.
    pub(crate) fn rotated_by_d_node(&self, a: i32, d: Id<DNode>, second: bool) -> i32 {
        let node = &self.d_nodes[d];
        let data_flags = node.data.flags;
        let locked = data_flags & SPECIFIED_AND_LOCKED == SPECIFIED_AND_LOCKED;
        let root = node.circle_roots[1];
        if node.kind.0 == 4 || self.ellipse_ellipse_coi(d) {
            // 0x85ae59 to 0x85ae6e, and `lea eax, [rax+rax−2]` with `and eax, 2` at 0x85ae91.
            let step = if locked {
                2 * i32::from(data_flags & flags::MEASURED_SIDE == 0)
            } else {
                (2 * root - 2) & 2
            };
            return (a + step) & 3;
        }
        // 0x85aeb4 to 0x85af0d: the bit is the measured side, or bit 1 of (root − 1). With the lock of the alignment,
        // the step is 3 if the bit agrees with `second`. Without it, the step is 3 if the bit does not agree.
        let three = if locked {
            (data_flags & flags::MEASURED_SIDE != 0) == second
        } else {
            ((root - 1) & 2 != 0) != second
        };
        (a + if three { 3 } else { 1 }) & 3
    }

    /// `DCM2_pp_alignment_handler::reset(list)` (0x85cb70): the alignment class of each g node of `list` becomes 0.
    /// O(n).
    ///
    /// A set g node of the application then gets the same function on its member list (slot 26), and
    /// `zero_pp_alignments_on_passive` (0x961800) of slot 228 (the set itself). That function acts only on the passive
    /// members (+656), which only `move_passive_set_members` (0x960b20) makes: the prune stops before it
    /// (`move_passive_in_set` of the module `scalable_prune`), thus the object is null.
    ///
    /// # Panics
    ///
    /// For a resolved set (`DCM2_resolved_set`, slot 228): measured, no recorded scenario has one.
    fn pp_reset(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.g_nodes[g].pp_class = 0;
            if let Some(data) = self.g_nodes[g].app_set.as_deref() {
                let members = data.members;
                self.pp_reset(members);
                continue;
            }
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 || self.g_nodes[g].set.is_some() {
                not_measured("reset of a set", 0x85_cb70);
            }
        }
    }

    /// `DCM2_pp_alignment_handler::alignment_specified_stage()` (0x85cca0, decompiled line 682 of
    /// `prune_overconstrained`). O(n + d·c) for n g nodes, d d nodes, and c the g nodes of the classes.
    ///
    /// The stage byte becomes 1, and the unknown list (+56) and the resolved list (+72) get [`Self::pp_reset`]. If
    /// the pp counter (global data +172) is not 0, each d node of the four stage lists that counts as alignment
    /// specified and has `pp_alignment_type` starts a new class at its first end, if that end has the class 0.
    pub(crate) fn alignment_specified_stage(&mut self, p: Id<Partition>, handler: &mut PpAlignmentHandler) {
        handler.specified_stage = true;
        let q = &self.partitions[p];
        let (unknown, resolved) = (q.unknown, q.resolved);
        self.pp_reset(unknown);
        self.pp_reset(resolved);
        let q = &self.partitions[p];
        if q.global_data.alignments.pp == 0 {
            return;
        }
        for list in stage_lists(q) {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                if !self.count_as_alignment_specified(d) || !self.pp_alignment_type(d) {
                    continue;
                }
                let g1 = self.pp_ends(d)[0];
                if self.g_nodes[g1].pp_class == 0 {
                    handler.counter += 4;
                    let class = handler.counter;
                    self.pp_propagate(g1, None, class, handler);
                }
            }
        }
    }

    /// `DCM2_pp_alignment_handler::propagate(g, from, class)` (0x85c0c0): `g` gets `class`, and the class goes
    /// through each bond of `g` except `from`, to the other end of each specified d node with `pp_alignment_type`.
    /// An other end that has the class with a different rotation puts the d node onto the flagged list (0x85c1d3).
    /// O(c·b) for c g nodes of the class with b bonds each.
    fn pp_propagate(&mut self, g: Id<GNode>, from: Option<Id<Bond>>, class: i32, handler: &mut PpAlignmentHandler) {
        self.g_nodes[g].pp_class = class;
        let base = class & !3;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == from {
                continue;
            }
            let d = self.bonds[h].d_node;
            if !self.count_as_alignment_specified(d) || !self.pp_alignment_type(d) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            let second = self.pp_ends(d)[1] == g;
            let rotation = self.rotated_by_d_node(class & 3, d, second);
            let other_class = self.g_nodes[other].pp_class;
            if base != other_class & !3 {
                self.pp_propagate(other, Some(pair), rotation + base, handler);
            } else if rotation != other_class & 3 {
                handler.push(d);
            }
        }
    }

    /// `DCM2_pp_alignment_handler::free_stage()` (0x85de10, decompiled line 1610 of `prune_overconstrained`). O(d·b)
    /// for d d nodes and b bonds of an end.
    ///
    /// If the pp counter (global data +172) is not 0: `do_free_bonds` ([`Self::do_free_bonds`]) on the four stage
    /// lists, then `set_roots` ([`Self::set_roots`]) on the four lists. Then `flag_OD_loops` ([`Self::flag_od_loops`])
    /// and the loop of the flagged d nodes, from the top of the list (the last push first): each flagged d node D gets
    /// `DCM2_d_node_util::set_not_resolvable` ([`Self::d_set_not_resolvable`]), and then each DISTANCE (the type 0) of
    /// the bond list of the first end of D, from the head, gets it too.
    pub(crate) fn free_stage(&mut self, p: Id<Partition>, handler: &mut PpAlignmentHandler) {
        let q = &self.partitions[p];
        if q.global_data.alignments.pp == 0 {
            return;
        }
        let lists = stage_lists(q);
        for list in lists {
            self.do_free_bonds(list, handler);
        }
        for list in lists {
            self.set_roots(list, handler);
        }
        self.flag_od_loops(p, handler);
        for d in handler.flagged.clone().into_iter().rev() {
            self.d_set_not_resolvable(d);
            let g1 = self.pp_ends(d)[0];
            self.distances_set_not_resolvable(g1);
        }
    }

    /// The loop of the bond list of the first end `g` in `free_stage` (0x85de10, decompiled lines 31 thru 50): each
    /// DISTANCE (the type 0) gets `DCM2_d_node_util::set_not_resolvable` ([`Self::d_set_not_resolvable`]). O(b) in
    /// the bonds of `g`.
    ///
    /// The walk keeps the head of the list at its start as the end mark, and goes to the next bond (+16) after each
    /// call. `set_not_resolvable` can unprune the d node, and `DCM2_h_node::activate` (0x61dbf0) moves a passive bond
    /// to the head of its list ([`Self::activate_bond`]). Thus the next bond of a moved bond is the old head, and the
    /// walk stops after the first bond that the call moves. Measured with `gdb` in the `matrix` seed 1164 (the first
    /// evaluate): the walk of the line 1 unprunes the internal distance of the lines 1 and 9 that `make_eqd_and_merge`
    /// (0x465f10) pruned, and stops. The internal distances of the lines 1 and 9 and of the lines 1 and 10 that
    /// `equal_bond_pruned` (0x488d50) pruned stay passive.
    fn distances_set_not_resolvable(&mut self, g: Id<GNode>) {
        let Some(start) = self.bond_lists[self.g_nodes[g].bonds].head() else {
            return;
        };
        let mut h = start;
        loop {
            let e = self.bonds[h].d_node;
            if self.d_nodes[e].kind.0 == 0 {
                self.d_set_not_resolvable(e);
            }
            let next = self.bonds[h]
                .links
                .next()
                .expect("a bond of the bond list of free_stage (0x85de10) is in the list");
            if next == start {
                return;
            }
            h = next;
        }
    }

    /// `DCM2_pp_alignment_handler::flag_OD_loops()` (0x85cea0). O(d·(n + b)) for d d nodes and the walks of the
    /// components.
    ///
    /// The d nodes of the dimension list (+104) and then of the system dimension list (+144) go onto a stack, and the
    /// function reads them from the top. Each d node D with no flag of a local `DCM2_flagged_nodes` list L gets the
    /// flag of L. If D has `pp_alignment_type`, `DCM2_find_one_point_components(first end of D, 3, lists,
    /// DCM2_d_node_condition_pp_aligned)` (0x76be10) gives the components of the bonds with the property bit 3 whose d
    /// nodes count as alignment specified and have `pp_alignment_type`. For each list and each component (from the
    /// head), the d nodes of the component (from the top of its stack) go onto L. If one of them is on the flagged list
    /// of the handler, each d node of the component goes onto the flagged list (0x85d34b), from the top.
    pub(crate) fn flag_od_loops(&mut self, p: Id<Partition>, handler: &mut PpAlignmentHandler) {
        let q = &self.partitions[p];
        let mut stack = nodes_of(&self.d_nodes, &self.d_lists, q.dimensions);
        stack.extend(nodes_of(&self.d_nodes, &self.d_lists, q.system_dimensions));
        let mut local: Vec<Id<DNode>> = Vec::new();
        while let Some(d) = stack.pop() {
            if local.contains(&d) {
                continue;
            }
            local.push(d);
            if !self.pp_alignment_type(d) {
                continue;
            }
            let g1 = self.pp_ends(d)[0];
            let condition = |s: &Self, e: Id<DNode>| s.count_as_alignment_specified(e) && s.pp_alignment_type(e);
            for list in self.find_one_point_components_with(g1, 3, Some(&condition)) {
                for component in list.components {
                    let mut flagged = false;
                    for &e in component.d_nodes.iter().rev() {
                        if handler.flagged.contains(&e) {
                            flagged = true;
                        }
                        if !local.contains(&e) {
                            local.push(e);
                        }
                    }
                    if flagged {
                        for &e in component.d_nodes.iter().rev() {
                            handler.push(e);
                        }
                    }
                }
            }
        }
    }

    /// `DCM2_pp_alignment_handler::add_constraint(d)` (0x85d5b0). The result is `true` if the d node goes onto the
    /// flagged list or gets [`Self::set_end_classes`]. O(c·b) in the classes of the ends.
    ///
    /// With two ends in one class (the class without the two low bits, not 0): if the rotation of the second end is
    /// not [`Self::rotated_by_d_node`] of the rotation of the first end, the d node goes onto the flagged list, and the
    /// result is `true`. Else the result is `false`. With other classes, `set_end_classes(d)`, and the result is `true`.
    pub(crate) fn pp_add_constraint(&mut self, d: Id<DNode>, handler: &mut PpAlignmentHandler) -> bool {
        let [g1, g2] = self.pp_ends(d);
        let (c1, c2) = (self.g_nodes[g1].pp_class, self.g_nodes[g2].pp_class);
        if c1 & !3 != 0 && c1 & !3 == c2 & !3 {
            if self.rotated_by_d_node(c1 & 3, d, false) != c2 & 3 {
                handler.push(d);
                return true;
            }
            return false;
        }
        self.set_end_classes(d, handler);
        true
    }

    /// `DCM2_pp_alignment_handler::process_new_constraint(d)` (0x85d640) of the new d node `d`, from
    /// `DCM2_d_node::initialise` (0x414740, after slot 258) when the partition holds the handler of a running prune
    /// (+2544). With the stage byte (+0), a d node that counts as alignment specified and has `pp_alignment_type` gets
    /// the steps of [`Self::pp_add_constraint`]. O(c·b) in the classes of the ends.
    pub(crate) fn pp_process_new_constraint(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        let staged = self.partitions[p]
            .pp_handler
            .as_ref()
            .is_some_and(|h| h.specified_stage);
        if !staged || !self.count_as_alignment_specified(d) || !self.pp_alignment_type(d) {
            return;
        }
        self.with_pp_handler(p, |s, handler| {
            let _ = s.pp_add_constraint(d, handler);
        });
    }

    /// `DCM2_d_node_util::set_not_resolvable(d)` (0x417490). O(1).
    ///
    /// If the two ends have the same bit 0x8000 of +488 (pre-resolved), slot 203 of `d` (`unprune`,
    /// [`Self::unprune_d_node_any`]). Then `d` and its two ends get the status 2 (slot 29, `NOT_RESOLVABLE`). If the
    /// two ends are in one set (`my_set(false)`), the set gets the status 2 too.
    pub(crate) fn d_set_not_resolvable(&mut self, d: Id<DNode>) {
        let [g1, g2] = self.pp_ends(d);
        let pre_resolved = |s: &Self, g: Id<GNode>| s.g_nodes[g].flags & PRE_RESOLVED != 0;
        if pre_resolved(self, g1) == pre_resolved(self, g2) {
            self.unprune_d_node_any(d);
        }
        self.set_d_status(d, NOT_RESOLVABLE);
        self.set_node_status(g1, NOT_RESOLVABLE);
        self.set_node_status(g2, NOT_RESOLVABLE);
        if let Some(set) = self.my_set(g1)
            && self.my_set(g2) == Some(set)
        {
            self.set_node_status(set, NOT_RESOLVABLE);
        }
    }

    /// `DCM2_d_node_util::set_symmetry_not_resolvable(S)` (0x418c00) of the SYMMETRIC d node `s`: its two ends and
    /// the three star d nodes of its star (+528, +536, +544) get the status 2 (slot 29). O(1).
    ///
    /// # Panics
    ///
    /// For a SYMMETRIC d node with no star (the original reads null).
    pub(crate) fn set_symmetry_not_resolvable(&mut self, s: Id<DNode>) {
        let [g1, g2] = self.pp_ends(s);
        self.set_node_status(g1, NOT_RESOLVABLE);
        self.set_node_status(g2, NOT_RESOLVABLE);
        let star = self.d_nodes[s]
            .star
            .expect("set_symmetry_not_resolvable (0x418c00) reads the star of the SYMMETRIC d node (+320)");
        for d in self.star_d_nodes(star) {
            self.set_d_status(d, NOT_RESOLVABLE);
        }
    }

    /// `DCM2_pp_alignment_handler::do_free_bonds(list)` (0x85d6f0). O(d + k²) for d d nodes and k selected d nodes.
    ///
    /// The d nodes with `pp_alignment_type` that do not count as alignment specified, and whose ends have different
    /// classes or a first end with the class 0, go onto a stack. Thus the stack gives them in the opposite sequence of
    /// the list. The insertion sort with [`Self::pp_order`] orders them (0x85d8b9 to 0x85d913), and each gets
    /// [`Self::set_end_classes`] in that order.
    ///
    /// # Panics
    ///
    /// For more than 35 d nodes: the quick sort with the seed 1234 (0x85d9b4). Measured, the most is 6.
    fn do_free_bonds(&mut self, list: Id<NodeList<DNode>>, handler: &mut PpAlignmentHandler) {
        let mut stack: Vec<Id<DNode>> = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if !self.pp_alignment_type(d) || self.count_as_alignment_specified(d) {
                continue;
            }
            let [c1, c2] = self.pp_ends(d).map(|g| self.g_nodes[g].pp_class & !3);
            if c2 != c1 || c1 == 0 {
                stack.push(d);
            }
        }
        stack.reverse();
        if stack.len() > INSERTION_SORT_LIMIT {
            not_measured("the quick sort of do_free_bonds", 0x85_d9b4);
        }
        for i in 1..stack.len() {
            let x = stack[i];
            let mut j = i;
            while j > 0 && self.pp_order(x, stack[j - 1]) {
                stack[j] = stack[j - 1];
                j -= 1;
            }
            stack[j] = x;
        }
        for d in stack {
            self.set_end_classes(d, handler);
        }
    }

    /// `order_fn(a, b)` (0x85b130): `true` if `a` comes before `b`. O(b) for b bonds of the four ends.
    ///
    /// The d node with the larger sum of [`Self::pp_unsatisfiedness`] of its two ends comes first (`comisd` with
    /// `ja`, thus a NaN goes to the next key). Then an active d node comes before a passive one (`DCM2_d_node::passive`,
    /// slot 106: the two bonds are passive). Then the smaller creation number comes first.
    fn pp_order(&self, a: Id<DNode>, b: Id<DNode>) -> bool {
        let sum = |d: Id<DNode>| {
            let [g1, g2] = self.pp_ends(d);
            let u1 = self.pp_unsatisfiedness(g1);
            let u2 = self.pp_unsatisfiedness(g2);
            u2 + u1
        };
        let (ua, ub) = (sum(a), sum(b));
        if ub > ua {
            return true;
        }
        if ua > ub {
            return false;
        }
        let passive = |d: Id<DNode>| self.d_nodes[d].bonds.iter().all(|&h| self.bonds[h].passive);
        match (passive(a), passive(b)) {
            (false, true) => true,
            (true, false) => false,
            _ => self.d_nodes[a].creation_number < self.d_nodes[b].creation_number,
        }
    }

    /// The unsatisfiedness of an end for `order_fn`: 0.0 for a fixed g node (+140 is 0), else `unsatisfiedness(bonds)`
    /// (0x85af20). O(b) for b bonds.
    ///
    /// For each d node of the bonds of `g` with `pp_alignment_type` and the flags 0x40 and 0x80: w is the direction of
    /// its first end (slot 172, `direction(true, true)`), negated for a PARALLEL without the measured side (0x10), and
    /// turned by a quarter for a PERPENDICULAR. Then the sum gets `|atan2(u × w, u · w)|`, with u the direction of its
    /// second end.
    fn pp_unsatisfiedness(&self, g: Id<GNode>) -> f64 {
        if self.g_nodes[g].fixed.0 == 0 {
            return 0.0;
        }
        let view = self.bond_globals().view;
        let mut sum = 0.0;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !self.pp_alignment_type(d) {
                continue;
            }
            let data_flags = self.d_nodes[d].data.flags;
            if data_flags & SPECIFIED_AND_LOCKED != SPECIFIED_AND_LOCKED {
                continue;
            }
            let [g1, g2] = self.pp_ends(d);
            let v = self.bond_geometry(g1).direction(&view);
            let side = data_flags & flags::MEASURED_SIDE != 0;
            let w = match (self.d_nodes[d].kind.0 == 4, side) {
                (true, true) => v,
                (true, false) => -v,
                (false, true) => Vec2::new(-v.y, v.x),
                (false, false) => Vec2::new(v.y, -v.x),
            };
            let u = self.bond_geometry(g2).direction(&view);
            let dot = u.dot(w);
            let cross = u.cross(w);
            // The original adds `fabs(a) + sum`. IEEE addition is commutative, thus `+=` gives the same bits.
            sum += d3u::maths::atan2(cross, dot).abs();
        }
        sum
    }

    /// `DCM2_pp_alignment_handler::set_end_classes(d)` (0x85c5d0): the classes of the two ends of `d`. O(1).
    ///
    /// - An end with the class 0 gets the class of the other end, with the rotation of [`Self::rotated_by_d_node`].
    /// - Two ends with the class 0 get a new class: the counter plus 4.
    /// - Two ends in the same class: with the flags 0x40 and 0x80, a rotation that does not agree pushes the d node
    ///   onto the flagged list (0x85c6ea).
    /// - Two ends in different classes: the class of the second end goes into the class of the first end
    ///   ([`Self::pp_invade`]).
    pub(crate) fn set_end_classes(&mut self, d: Id<DNode>, handler: &mut PpAlignmentHandler) {
        let [g1, g2] = self.pp_ends(d);
        let (c1, c2) = (self.g_nodes[g1].pp_class, self.g_nodes[g2].pp_class);
        let (k1, k2) = (c1 & !3, c2 & !3);
        match (k1 != 0, k2 != 0) {
            (true, true) if k1 == k2 => {
                let data_flags = self.d_nodes[d].data.flags;
                if data_flags & SPECIFIED_AND_LOCKED != SPECIFIED_AND_LOCKED {
                    return;
                }
                let unset = data_flags & flags::MEASURED_SIDE == 0;
                let step = if self.d_nodes[d].kind.0 == 4 {
                    2 * i32::from(unset)
                } else if unset {
                    3
                } else {
                    1
                };
                if c2 & 3 != (c1 + step) & 3 {
                    handler.push(d);
                }
            }
            (true, true) => {
                // 0x85c6f8: the class of the second end goes into the class of the first end. `delta` is the change
                // of the rotations, `(rotated − r2) mod 4`.
                let mut delta = self.rotated_by_d_node(c1 & 3, d, false) - (c2 & 3);
                if delta < 0 {
                    delta += 4;
                }
                self.pp_invade(g2, k2, k1, delta);
            }
            (true, false) => self.g_nodes[g2].pp_class = k1 + self.rotated_by_d_node(c1 & 3, d, false),
            (false, true) => self.g_nodes[g1].pp_class = k2 + self.rotated_by_d_node(c2 & 3, d, true),
            (false, false) => {
                handler.counter += 4;
                self.g_nodes[g1].pp_class = handler.counter;
                self.g_nodes[g2].pp_class = handler.counter + self.rotated_by_d_node(0, d, false);
            }
        }
    }

    /// The merge of the class `from` into the class `to` (the loops of `set_end_classes` at 0x85c718 and
    /// `DCM2_pp_alignment_handler::invade(g, h, from, to, delta)`, 0x85c1f0). O(c·b) for c g nodes of the class with b
    /// bonds each.
    ///
    /// `g` gets the class `to` with its rotation plus `delta`. Then each g node of the class `from` that a d node with
    /// `pp_alignment_type` connects to a changed g node gets the same change. The original recurses through `invade`,
    /// and each change makes the class of the g node different from `from`. Thus a stack gives the same classes.
    fn pp_invade(&mut self, g: Id<GNode>, from: i32, to: i32, delta: i32) {
        let rotate = |class: i32| to + ((class + delta) & 3);
        self.g_nodes[g].pp_class = rotate(self.g_nodes[g].pp_class);
        let mut stack = vec![g];
        while let Some(g) = stack.pop() {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                if !self.pp_alignment_type(self.bonds[h].d_node) {
                    continue;
                }
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                let other = self.bonds[pair].g_node;
                let class = self.g_nodes[other].pp_class;
                if class & !3 == from {
                    self.g_nodes[other].pp_class = rotate(class);
                    stack.push(other);
                }
            }
        }
    }

    /// `DCM2_d_node::set_circle_root(r, apply, chirality)` (0x405b40). O(1).
    ///
    /// With `apply`: the chirality 0 writes +240 with no condition, and the chirality 1 does not. Then +244 gets `r`
    /// unless the root lock holds a different value. Other chiralities and `apply` false change nothing.
    pub(crate) fn set_circle_root_to(&mut self, d: Id<DNode>, root: i32, apply: bool, chirality: i32) {
        if !apply {
            return;
        }
        let node = &mut self.d_nodes[d];
        match chirality {
            0 => node.circle_roots[0] = root,
            1 => {}
            _ => return,
        }
        if !node.data.root_locked() || node.circle_roots[1] == root {
            node.circle_roots[1] = root;
        }
    }

    /// `DCM2_pp_alignment_handler::set_roots(list)` (0x85c890). O(d).
    ///
    /// For each d node with `pp_alignment_type` (not an identity of an ellipse): if its two ends have the class 0, it
    /// does not change. Else an end with the class 0 gets the class of the other end (0x85c964 and 0x85cb18). Then:
    ///
    /// - A d node that does not count as alignment specified gets the circle root of the difference of the two
    ///   rotations ([`rotation_root`]) with [`Self::set_circle_root_to`].
    /// - A specified d node with the flag 0x80 gets the root 1 with the measured side (0x10), else 2 for a PARALLEL and
    ///   3 for a PERPENDICULAR.
    ///
    /// Each of these d nodes then gets the root lock (0x85c9b4), also a specified d node with no flag 0x80.
    ///
    /// A d node on the flagged list of the handler does not change. A SYMMETRIC (the type 9) or a circular pattern
    /// (slot 5 of the dimension data) with the flags 0x40 and 0x80 gets `DCM2_dimension_data::set_root(r, true, 0)`
    /// and the root lock of its dimension data: for the type 9, r is 1 with the measured side (0x10), else 2. For a
    /// circular pattern, the root 1 with the measured side loses 1 if the root − 1 is odd, and without it gains 1 if
    /// the root − 1 is even. An identity of an ellipse with a class gets the root 2 for the rotation 2, else 1, in its
    /// dimension data (0x85cab8), and the root lock.
    fn set_roots(&mut self, list: Id<NodeList<DNode>>, handler: &PpAlignmentHandler) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            if handler.flagged.contains(&d) {
                continue;
            }
            let data_flags = self.d_nodes[d].data.flags;
            let circular = self.patterned_d(d).is_some_and(|data| data.circular);
            if self.d_nodes[d].kind.0 == 9 || circular {
                if data_flags & SPECIFIED_AND_LOCKED != SPECIFIED_AND_LOCKED {
                    continue;
                }
                let root = if self.d_nodes[d].kind.0 == 9 {
                    if data_flags & flags::MEASURED_SIDE != 0 { 1 } else { 2 }
                } else {
                    let r = self.d_nodes[d].data.root(1);
                    let odd = (r - 1) & 1 != 0;
                    if data_flags & flags::MEASURED_SIDE != 0 {
                        r - i32::from(odd)
                    } else {
                        r + i32::from(!odd)
                    }
                };
                let data = &mut self.d_nodes[d].data;
                data.set_root(root, true, 0);
                data.flags |= flags::ROOT_LOCK;
                continue;
            }
            let [g1, g2] = self.pp_ends(d);
            let (mut c1, mut c2) = (self.g_nodes[g1].pp_class, self.g_nodes[g2].pp_class);
            if self.ellipse_ellipse_coi(d) {
                if c1 | c2 == 0 {
                    continue;
                }
                // 0x85cab8: the root 2 for the rotation 2, else 1, into the dimension data, and the root lock.
                let root = if rotation_root(c1, c2) == 2 { 2 } else { 1 };
                let data = &mut self.d_nodes[d].data;
                data.set_root(root, true, 0);
                data.flags |= flags::ROOT_LOCK;
                continue;
            }
            if !self.pp_alignment_type(d) || c1 | c2 == 0 {
                continue;
            }
            if c1 == 0 {
                self.g_nodes[g1].pp_class = c2;
                c1 = c2;
            } else if c2 == 0 {
                self.g_nodes[g2].pp_class = c1;
                c2 = c1;
            }
            let root = if !self.count_as_alignment_specified(d) {
                Some(rotation_root(c1, c2))
            } else if data_flags & flags::ALIGNMENT_LOCKED != 0 {
                Some(if data_flags & flags::MEASURED_SIDE != 0 {
                    1
                } else {
                    2 + i32::from(self.d_nodes[d].kind.0 == 5)
                })
            } else {
                None
            };
            if let Some(root) = root {
                self.set_circle_root_to(d, root, true, 0);
            }
            self.d_nodes[d].data.flags |= flags::ROOT_LOCK;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The system, the partition, the three lines, and the PARALLEL and the PERPENDICULAR of [`lines`].
    type Lines = (System<TestApp>, Id<Partition>, [Id<GNode>; 3], [Id<DNode>; 2]);

    /// The lines 1, 2, and 3 with the PARALLEL 10 between 1 and 2 and the PERPENDICULAR 11 between 2 and 3, in their
    /// partition, with the pp counter 1. Return the system, the partition, the lines, and the two d nodes.
    fn lines() -> Lines {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        app.dimensions.insert(10, (DType::Parallel, 0.0));
        app.dimensions.insert(11, (DType::Perpendicular, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        let parallel = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a parallel");
        let perpendicular = s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("a perpendicular");
        s.partition();
        let p = s.partition_of_d(parallel);
        s.partitions[p].global_data.alignments.pp = 1;
        (s, p, g, [parallel, perpendicular])
    }

    #[test]
    fn the_rotation_of_a_parallel_and_of_a_perpendicular() {
        let (mut s, _, _, [parallel, perpendicular]) = lines();
        for d in [parallel, perpendicular] {
            s.d_nodes[d].data.flags |= SPECIFIED_AND_LOCKED | flags::MEASURED_SIDE;
        }
        assert_eq!(s.rotated_by_d_node(1, parallel, false), 1);
        assert_eq!(s.rotated_by_d_node(1, perpendicular, false), 2);
        assert_eq!(s.rotated_by_d_node(1, perpendicular, true), 0);
        s.d_nodes[parallel].data.flags &= !flags::MEASURED_SIDE;
        assert_eq!(s.rotated_by_d_node(3, parallel, true), 1);
        // With no lock of the alignment, the circle root +244 gives the step.
        for (root, parallel_step, perpendicular_step) in [(1, 0, 1), (2, 2, 1), (3, 0, 3), (0, 2, 3)] {
            for d in [parallel, perpendicular] {
                s.d_nodes[d].data.flags &= !SPECIFIED_AND_LOCKED;
                s.d_nodes[d].circle_roots[1] = root;
            }
            assert_eq!(s.rotated_by_d_node(0, parallel, false), parallel_step, "root {root}");
            assert_eq!(
                s.rotated_by_d_node(0, perpendicular, false),
                perpendicular_step,
                "root {root}"
            );
        }
    }

    #[test]
    fn the_specified_stage_spreads_one_class_through_the_specified_d_nodes() {
        let (mut s, p, g, [parallel, perpendicular]) = lines();
        for d in [parallel, perpendicular] {
            s.d_nodes[d].data.flags |= SPECIFIED_AND_LOCKED | flags::MEASURED_SIDE;
        }
        s.g_nodes[g[2]].pp_class = 77;
        let mut handler = PpAlignmentHandler::default();
        s.alignment_specified_stage(p, &mut handler);
        assert!(handler.specified_stage);
        assert_eq!(handler.counter, 4);
        // The measured side gives the step 0 for the PARALLEL and 1 for the PERPENDICULAR from its first end.
        assert_eq!(g.map(|x| s.g_nodes[x].pp_class), [4, 4, 5]);
        // With the pp counter 0, only the reset of the classes occurs.
        s.partitions[p].global_data.alignments.pp = 0;
        s.alignment_specified_stage(p, &mut handler);
        assert_eq!(g.map(|x| s.g_nodes[x].pp_class), [0, 0, 0]);
        assert_eq!(handler.counter, 4);
    }

    #[test]
    fn the_free_stage_writes_the_roots_and_the_root_lock() {
        let (mut s, p, g, [parallel, perpendicular]) = lines();
        for d in [parallel, perpendicular] {
            s.d_nodes[d].circle_roots = [2, 2];
            s.d_nodes[d].data.flags &= !(SPECIFIED_AND_LOCKED | flags::ROOT_LOCK);
        }
        let mut handler = PpAlignmentHandler::default();
        s.free_stage(p, &mut handler);
        // The two d nodes are active and have no locked alignment, thus the smaller creation number goes first: the
        // PARALLEL gets the new class 4, and its root 2 gives the step 2. The PERPENDICULAR then gives the line 3 the
        // rotation 2 + 1. The roots are the differences of the rotations.
        assert_eq!(handler.counter, 4);
        assert_eq!(g.map(|x| s.g_nodes[x].pp_class), [4, 6, 7]);
        assert_eq!(s.d_nodes[parallel].circle_roots, [2, 2]);
        assert_eq!(s.d_nodes[perpendicular].circle_roots, [1, 1]);
        for d in [parallel, perpendicular] {
            assert!(s.d_nodes[d].data.root_locked());
        }
        // A locked root keeps its value, but +240 gets the new root.
        s.d_nodes[perpendicular].circle_roots = [0, 3];
        s.set_circle_root_to(perpendicular, 1, true, 0);
        assert_eq!(s.d_nodes[perpendicular].circle_roots, [1, 3]);
        s.set_circle_root_to(perpendicular, 2, true, 1);
        assert_eq!(s.d_nodes[perpendicular].circle_roots, [1, 3]);
        s.set_circle_root_to(perpendicular, 2, false, 0);
        assert_eq!(s.d_nodes[perpendicular].circle_roots, [1, 3]);
    }

    #[test]
    fn the_first_end_gets_the_class_of_the_second_end_and_a_specified_root() {
        let (mut s, p, g, [_, perpendicular]) = lines();
        s.d_nodes[perpendicular].circle_roots = [1, 1];
        s.d_nodes[perpendicular].data.flags &= !(SPECIFIED_AND_LOCKED | flags::ROOT_LOCK);
        s.g_nodes[g[2]].pp_class = 8;
        let mut handler = PpAlignmentHandler::default();
        s.set_end_classes(perpendicular, &mut handler);
        // The root 1 gives the bit 0, which does not agree with the second end: the step 3.
        assert_eq!(s.g_nodes[g[1]].pp_class, 11);
        assert_eq!(handler, PpAlignmentHandler::default());
        // A specified PERPENDICULAR with the lock of the alignment and the measured side (the flags 0xd0) gets the
        // root 1. Without the measured side, it gets the root 3.
        s.d_nodes[perpendicular].data.flags |= SPECIFIED_AND_LOCKED | flags::MEASURED_SIDE;
        s.d_nodes[perpendicular].circle_roots = [3, 3];
        let dimensions = s.partitions[p].dimensions;
        s.set_roots(dimensions, &handler);
        assert_eq!(s.d_nodes[perpendicular].circle_roots, [1, 1]);
        assert!(s.d_nodes[perpendicular].data.root_locked());
        s.d_nodes[perpendicular].data.flags &= !(flags::MEASURED_SIDE | flags::ROOT_LOCK);
        s.set_roots(dimensions, &handler);
        assert_eq!(s.d_nodes[perpendicular].circle_roots, [3, 3]);
    }

    #[test]
    fn the_merge_moves_the_class_of_the_second_end_into_the_class_of_the_first_end() {
        let (mut s, _, g, [parallel, _]) = lines();
        s.d_nodes[parallel].circle_roots = [1, 1];
        s.d_nodes[parallel].data.flags &= !SPECIFIED_AND_LOCKED;
        for (x, class) in g.into_iter().zip([4, 9, 10]) {
            s.g_nodes[x].pp_class = class;
        }
        let mut handler = PpAlignmentHandler::default();
        s.set_end_classes(parallel, &mut handler);
        // The root 1 gives the step 0, thus the line 2 wants the rotation 0: the change is 3. The PERPENDICULAR takes
        // the line 3 into the class 4 with the same change.
        assert_eq!(g.map(|x| s.g_nodes[x].pp_class), [4, 4, 5]);
        assert_eq!(handler, PpAlignmentHandler::default());
    }

    #[test]
    fn the_order_puts_the_active_d_node_and_then_the_older_one_first() {
        let (mut s, _, _, [parallel, perpendicular]) = lines();
        assert!(s.pp_order(parallel, perpendicular));
        assert!(!s.pp_order(perpendicular, parallel));
        assert!(!s.pp_order(parallel, parallel));
        for h in s.d_nodes[parallel].bonds {
            s.bonds[h].passive = true;
        }
        assert!(s.pp_order(perpendicular, parallel));
        assert!(!s.pp_order(parallel, perpendicular));
    }

    /// The point 1 with a DISTANCE to each of the points 2, 3, and 4. The DISTANCEs to 3 and 4 are passive. The walk
    /// of the free stage unprunes the first passive DISTANCE of the bond list, which then goes to the head of the list.
    /// Its next bond is the old head, thus the walk stops, and the second passive DISTANCE stays passive (the walk of
    /// 0x85de10, measured in the `matrix` seed 1164).
    #[test]
    fn the_walk_of_the_free_stage_stops_after_the_first_bond_that_it_activates() {
        let mut app = TestApp::default();
        for (a, x) in [(1, 0.0), (2, 1.0), (3, 2.0), (4, 3.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        for a in [10, 11, 12] {
            app.dimensions.insert(a, (DType::Distance, 1.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let d =
            [(10, 1), (11, 2), (12, 3)].map(|(a, i)| s.add_d(AppPtr::from_addr(a), g[0], g[i]).expect("a distance"));
        s.make_passive(d[1]);
        s.make_passive(d[2]);
        let passive: Vec<Id<DNode>> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[0]].bonds)
            .into_iter()
            .filter(|&h| s.bonds[h].passive)
            .map(|h| s.bonds[h].d_node)
            .collect();
        assert_eq!(passive.len(), 2);
        s.distances_set_not_resolvable(g[0]);
        let active = |s: &System<TestApp>, x: Id<DNode>| s.d_nodes[x].bonds.iter().all(|&h| !s.bonds[h].passive);
        assert!(active(&s, d[0]));
        assert!(active(&s, passive[0]));
        assert!(s.d_nodes[passive[1]].bonds.iter().all(|&h| s.bonds[h].passive));
        assert_eq!(s.d_status(passive[0]), NOT_RESOLVABLE);
        assert_ne!(s.d_status(passive[1]), NOT_RESOLVABLE);
    }

    #[test]
    fn the_unsatisfiedness_sums_the_angles_of_the_locked_alignments() {
        let (mut s, _, g, [parallel, perpendicular]) = lines();
        assert_eq!(s.pp_unsatisfiedness(g[1]).to_bits(), 0.0_f64.to_bits());
        for d in [parallel, perpendicular] {
            s.d_nodes[d].data.flags |= SPECIFIED_AND_LOCKED;
        }
        // The PARALLEL without the measured side wants the opposite direction, thus its angle is pi. The
        // PERPENDICULAR of the lines 2 and 3 wants (0, −1) for the line 3, thus its angle is pi too.
        let expected = std::f64::consts::PI + std::f64::consts::PI;
        assert_eq!(s.pp_unsatisfiedness(g[1]).to_bits(), expected.to_bits());
        s.fix(g[1]);
        assert_eq!(s.pp_unsatisfiedness(g[1]).to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    fn the_root_of_two_rotations() {
        assert_eq!(rotation_root(0, 0), 1);
        assert_eq!(rotation_root(1, 3), 2);
        assert_eq!(rotation_root(4, 7), 3);
        assert_eq!(rotation_root(3, 0), 1);
        assert_eq!(rotation_root(2, 1), 3);
    }
}
