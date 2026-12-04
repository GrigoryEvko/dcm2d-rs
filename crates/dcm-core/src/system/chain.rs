//! The chain finder of option 10180 (`FCHAIN_SOLVING`): `DCM2_chain_finder::find` (0x64e680) and its helpers.
//!
//! A chain is a path of points that DISTANCE constraints connect. Each point inside the path has exactly two
//! DISTANCE bonds to points, and its other bonds start trees that the resolve can do after the point. The two ends of
//! a chain are nodes (`is_node`, 0x636db0): a fixed point, a point with a resolving bias of 2, a point with
//! the mask 0x20 of +488, or a point with one DISTANCE bond to a point or with three or more. `find` makes a
//! `DCM2_chain_g_node` (type 22, `CHAIN`) for each open chain of four points or more. It sends each closed chain of
//! five points or more to `split_closed_chain` (0x64db00).
//!
//! # The chain g node
//!
//! A chain g node (0x240 bytes, constructor 0x2d92b0) holds the members of one chain ([`ChainData`]). It has no
//! freedom and no bond. Its geometry is internal and has the type 22. The members are the points of the walk in the
//! walk order: the first member is the start node of the walk. The two ends of the chain are the first and the last
//! member.
//!
//! The original keeps a stack of 128 items on the call stack and moves to the heap when it is full. A stack is a `Vec`
//! here: the top is the last item. The finder flags (a `DCM2_flag` on the g nodes and a `DCM2_auto_reset_flag` on
//! the bonds) are sets that live for one call of `find`.

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, FixedState, GNode, Geometry};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};

mod compute;
mod resolve;
mod variable;

pub use variable::VariableData;

/// The bit of +296 of a d node for a bond between two identical classes (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The mask of +488 that makes a point a node of the chains.
const CHAIN_NODE_MASK: u32 = 0x20;
/// The mask of +488 of an end of a chain: `add_members` (0x2d95d0) sets it.
pub const CHAIN_END: u32 = 0x2000;
/// The mask of +488 of an inner member of a chain and of its identicals: `add_members` (0x2d95d0) sets it.
pub const CHAIN_INNER: u32 = 0x4000;
/// The resolvable code (slot 165) of a node that its active bonds fully define.
const RESOLVABLE: i32 = 4;
/// The depth at which `resolvable_tree_rec` stops with `false`.
const TREE_DEPTH_LIMIT: i32 = 5;

/// The data of a `DCM2_chain_g_node` (+528 thru +575).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChainData {
    /// The members (+536, their count at +528): the points of the walk in the walk order. The first and the last
    /// member are the ends.
    pub members: Vec<Id<GNode>>,
    /// The d nodes (+544): the d node `i` connects the members `i` and `i + 1`
    pub d_nodes: Vec<Id<DNode>>,
    /// The root numbers of the first and the last end (+552, +556). The constructor writes −1 into the two.
    pub end_roots: [i32; 2],
    /// The internal DISTANCE d node between the two ends (+560): `resolve` (0x2d9940) makes it
    pub d_node: Option<Id<DNode>>,
    /// The `DCM2_variable_g_node` of the internal d node (+568): `resolve` (0x2d9940) makes it
    pub variable: Option<Id<GNode>>,
}

/// A walk of `find` with four g nodes or more: an open chain, or a closed chain for `split_closed_chain`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FoundChain {
    /// `true` for a closed chain: the first and the last g node have the same identity class (+144). `find` sends a
    /// closed chain of five g nodes or more to `split_closed_chain` (0x64db00).
    pub closed: bool,
    /// The d nodes in the order of the chain: the d node stack of `find`, from its bottom
    pub d_nodes: Vec<Id<DNode>>,
    /// The g nodes in the order of the chain: the g node stack of `find`, from its bottom. The first is the node
    /// where the walk starts.
    pub g_nodes: Vec<Id<GNode>>,
}

/// The two flags of one call of `find`.
#[derive(Debug, Default)]
struct FinderFlags {
    /// The `DCM2_flag` on the g nodes (the local object at rsp+0x50 of `find`): the points of a walk, with their
    /// identicals
    nodes: HashSet<Id<GNode>>,
    /// The `DCM2_auto_reset_flag` on the bonds (finder +24): the bonds that do not start a resolvable tree
    bonds: HashSet<Id<Bond>>,
}

impl<F: Application> System<F> {
    /// `DCM2_chain_finder::find()` (0x64e680) on `unknown_list` and the chain list (+240) of a partition. The result
    /// is the chain g nodes that `find` makes, in the order of their creation. O(n·b) in the nodes and the bonds,
    /// plus the trees of `resolvable_tree` (0x636bb0).
    ///
    /// Each open walk of [`Self::chain_walks`] makes a chain g node ([`Self::make_chain_node`]). A closed walk goes to
    /// [`Self::split_closed_chain`]. The original puts each new chain g node at the head of the chain list. After
    /// the walks, it moves the head of the chain list to the head of `unknown_list` until the chain list is empty.
    /// Thus the chain g nodes are at the head of `unknown_list` in the order of their creation.
    ///
    /// Each new chain of an open walk also adds 1 to the solve status 12 of its partition (slot 224, `idim_sys`), with
    /// `DCM2_solve_statuses::private_increment` (module `solve_statuses`).
    pub fn chain_finder_find(&mut self, p: Id<Partition>) -> Vec<Id<GNode>> {
        let mut made = Vec::new();
        self.chain_walks(p, |s, chain| {
            if chain.closed {
                made.extend(s.split_closed_chain(p, &chain));
            } else {
                made.push(s.make_chain_node(p, &chain.d_nodes, &chain.g_nodes));
                s.statuses_of(p)
                    .increment(super::solve_statuses::Stat::NumberOfChains, 1);
            }
        });
        let unknown = self.partitions[p].unknown;
        for &c in made.iter().rev() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, c, Some(unknown), None);
        }
        made
    }

    /// The walks of `find` (0x64e680, decompiled lines 60 to 176): `on_walk` gets each walk of four g nodes or more,
    /// except a closed walk of four g nodes. O(n·b), as [`Self::chain_finder_find`].
    ///
    /// For each point of `unknown_list` from the head that has no flag and that is a node: the point gets the flag
    /// with its identicals. Then each bond of the node stack starts a walk (`find_chain`, 0x637440). A walk of three
    /// g nodes or less makes nothing.
    ///
    /// A set member (`DCM2_g_node::my_set(g, 0)`) is a node. In `resolvable_tree_rec`, a bond to a set member asks
    /// the resolvable test of the set.
    pub fn chain_walks(&mut self, p: Id<Partition>, mut on_walk: impl FnMut(&mut Self, FoundChain)) {
        let unknown = self.partitions[p].unknown;
        let Some(head) = self.g_lists[unknown].head() else {
            return;
        };
        let mut flags = FinderFlags::default();
        let mut g = head;
        loop {
            let point = self.geometry(g).kind == GeometryKind::POINT;
            if point && !flags.nodes.contains(&g) {
                let mut starts = Vec::new();
                if self.chain_is_node(g, &mut starts, None, &mut flags) {
                    self.flag_active_identicals(g, &mut flags.nodes);
                    while let Some(h) = starts.pop() {
                        let mut d_nodes = Vec::new();
                        let mut g_nodes = vec![self.bonds[h].g_node];
                        self.find_chain(h, &mut d_nodes, &mut g_nodes, &mut flags);
                        if let Some(chain) = self.found_chain(d_nodes, g_nodes) {
                            on_walk(self, chain);
                        }
                    }
                }
            }
            g = self.g_nodes[g].links.next().expect("a node of a list has a next node");
            if g == head {
                return;
            }
        }
    }

    /// Make a chain g node for an open walk (`find`, decompiled lines 131 to 151): a new internal `DCM2_geometry` of
    /// the type 22 (0x5b3e20), the g node (0x2d92b0), `DCM2_g_node::initialise` (0x5fa9b0), and `add_members`
    /// (0x2d95d0). The node is in no list. O(n) in the members.
    ///
    /// The geometry constructor writes 0 into +32 (an internal geometry), +36 (no creation number), and +40 (no
    /// application pointer).
    pub fn make_chain_node(&mut self, p: Id<Partition>, d_nodes: &[Id<DNode>], g_nodes: &[Id<GNode>]) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::CHAIN, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let chain = self.insert_g_node(geometry, bonds);
        self.g_nodes[chain].chain = Some(Box::new(ChainData {
            members: Vec::new(),
            d_nodes: Vec::new(),
            end_roots: [-1, -1],
            d_node: None,
            variable: None,
        }));
        self.initialise_g_node(p, chain);
        self.add_chain_members(chain, d_nodes, g_nodes);
        chain
    }

    /// `DCM2_chain_g_node::add_members(d_stack, g_stack)` (0x2d95d0). O(n) in the members and their identicals.
    ///
    /// A `d3_stl` stack grows down: its data pointer (+1032) is the top, and the item `k` is at `data[k]` from the
    /// top. `add_members` writes `members[i] = data[n − 1 − i]`, thus the members are the g stack from its bottom:
    /// the walk order, with the start node first. The d nodes are the d stack from its bottom in the same way.
    ///
    /// Each end gets the mask [`CHAIN_END`] and the chain in its chain array (`add_to_chains`, 0x2d94b0). The depth
    /// of the chain is the minimum depth of the ends that have a depth. Each identical of an inner member
    /// (`stack_identicals`, 0x606310, from the top of the stack) gets the mask [`CHAIN_INNER`] and the chain in its
    /// chain array.
    fn add_chain_members(&mut self, chain: Id<GNode>, d_nodes: &[Id<DNode>], g_nodes: &[Id<GNode>]) {
        let members = g_nodes.to_vec();
        let last = members.len() - 1;
        for (i, &m) in members.iter().enumerate() {
            if i == 0 || i == last {
                let node = &mut self.g_nodes[m];
                node.flags |= CHAIN_END;
                node.chains.push(chain);
                let depth = node.depth;
                let own = &mut self.g_nodes[chain].depth;
                if depth != -1 && (*own == -1 || *own > depth) {
                    *own = depth;
                }
            } else {
                for x in self.stack_identicals(m).into_iter().rev() {
                    self.g_nodes[x].flags |= CHAIN_INNER;
                    self.g_nodes[x].chains.push(chain);
                }
            }
        }
        let data = self.g_nodes[chain]
            .chain
            .as_mut()
            .expect("a chain g node has chain data");
        data.members = members;
        data.d_nodes = d_nodes.to_vec();
    }

    /// `DCM2_g_node::stack_identicals(stack, null, false)` (0x5fc540) with `DCM2_g_node_util::stack_identicals(g,
    /// flag, stack, null, false, false, false, false)` (0x606310). O(n + b) in the identicals.
    ///
    /// The walk pushes `g`, then goes depth first through each node that an identity bond (bit 0 of d +296) connects.
    /// The bond loop of a node stops at its first passive bond (+52 is 1), thus it reads only the active bonds. A node
    /// with the flag of the walk (a new `DCM2_auto_reset_flag`) is not pushed again. The result is the stack in its
    /// push sequence: `g` is at the bottom. The callers in the chains and in `computed_already` read the stack from
    /// its top, thus from the last item of the result.
    pub(crate) fn stack_identicals(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        let mut flagged = HashSet::new();
        self.stack_identicals_from(g, &mut flagged, &mut stack);
        stack
    }

    /// The recursion of [`Self::stack_identicals`]. O(n + b) in the identicals.
    fn stack_identicals_from(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        stack.push(g);
        flagged.insert(g);
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.other_node(h);
            if !flagged.contains(&other) {
                self.stack_identicals_from(other, flagged, stack);
            }
        }
    }

    /// The erase of a chain g node or of its variable g node in `DCM2_g_node::clean_up` (0x5fb440). `system(true)` is
    /// true for the two, because their geometries are internal. Thus slot 21 erases them. O(1).
    ///
    /// - `DCM2_chain_g_node::erase` (0x2d98f0) frees the members (+536) and the d nodes (+544), then calls
    ///   `DCM2_g_node::erase` (0x5fb5b0).
    /// - `DCM2_variable_g_node::erase` (0xb7f840) sends no `erasing` notice. Step 2 of `clean_up_nodes` erased the
    ///   internal d node before (`DCM2_d_node::erase`, 0x414e70). That d node is a system node, thus
    ///   `erase_from_v_node_erase` (0xb7fa60) erased only the cf node and wrote 0 into +528. The variable has no ic
    ///   node (+536) and no +544, thus `DCM2_g_node::erase` follows. The d node in [`VariableData`] is stale after
    ///   step 2. The erase removes it from [`System::chain_variables`], and no other code reads it.
    /// - `DCM2_g_node::erase` of an internal node sends no `erased_node`. The node leaves its list, and the erase
    ///   frees the bond list, the geometry, and the node.
    ///
    /// # Panics
    ///
    /// If the node is not a chain g node or a variable g node, or if it has a bond.
    pub(crate) fn erase_chain_node(&mut self, g: Id<GNode>) {
        let node = &self.g_nodes[g];
        assert!(
            node.chain.is_some() || node.variable.is_some(),
            "erase_chain_node (0x2d98f0, 0xb7f840) of a node that is not a chain g node or a variable g node"
        );
        let list = node.bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a chain g node or a variable g node with a bond (0x5fb5b0)"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the node is in the arena");
        if let Some(variable) = &node.variable {
            self.chain_variables.remove(&variable.d_node);
        }
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }

    /// `DCM2_chain_finder::split_closed_chain(d_stack, g_stack, g2, globals)` (0x64db00): divide a closed walk of five
    /// g nodes or more into two chains. Return the two chain g nodes in the order of their creation. O(n) in the
    /// members.
    ///
    /// The item k of a stack is the item k from its top: t_k is the g node n − 1 − k of the walk, and s_k is the d
    /// node n − 2 − k. S is Σ v(s_k) (`value + S`), with the signed values of the dimension data.
    ///
    /// 1. From the top: c_k = c_{k−1} + v(s_k). The best k has the least |S·0.5 − c_k|, with B = S at the start
    ///    and the change only if B > |S·0.5 − c_k| (`comisd` with `jbe`). Then the split index x is k + 1.
    /// 2. From the bottom (k = n − 2 down to 0), with the sums from the bottom: a better k makes x = k.
    /// 3. The first chain gets t_0 to t_x and s_0 to s_{x−1}. The second chain gets t_x to t_{n−1} and s_x to
    ///    s_{n−2}. Each new stack has the first pushed item at its bottom, thus the members are in that order.
    /// 4. Each chain: a `DCM2_geometry` of the type 22, the chain g node, `initialise`, and `add_members`
    ///    ([`Self::make_chain_node`]). Then the solve status 12 of the g2 globals of the finder gets 1.
    pub fn split_closed_chain(&mut self, p: Id<Partition>, chain: &FoundChain) -> [Id<GNode>; 2] {
        use super::solve_statuses::Stat;
        let n = chain.g_nodes.len();
        let tops: Vec<Id<GNode>> = chain.g_nodes.iter().rev().copied().collect();
        let d_tops: Vec<Id<DNode>> = chain.d_nodes.iter().rev().copied().collect();
        let x = self.closed_chain_split_index(&d_tops);
        let first = self.make_chain_node(p, &d_tops[..x], &tops[..=x]);
        self.statuses_of(p).increment(Stat::NumberOfChains, 1);
        let second = self.make_chain_node(p, &d_tops[x..n - 1], &tops[x..]);
        self.statuses_of(p).increment(Stat::NumberOfChains, 1);
        [first, second]
    }

    /// The split index of [`Self::split_closed_chain`] (0x64db00, decompiled lines 140 to 217) for the d nodes from
    /// the top of the d stack. O(n).
    fn closed_chain_split_index(&self, d_tops: &[Id<DNode>]) -> usize {
        let values: Vec<f64> = d_tops.iter().map(|&d| self.d_nodes[d].data.value()).collect();
        let total = values.iter().fold(0.0, |s, v| v + s);
        let half = total * 0.5;
        let (mut best, mut index, mut forward) = (total, 0, false);
        let mut cumulative = 0.0;
        for (k, v) in values.iter().enumerate() {
            cumulative += v;
            let gap = (half - cumulative).abs();
            if best > gap {
                (best, index, forward) = (gap, k, true);
            }
        }
        cumulative = 0.0;
        for (k, v) in values.iter().enumerate().rev() {
            cumulative += v;
            let gap = (half - cumulative).abs();
            if best > gap {
                (best, index, forward) = (gap, k, false);
            }
        }
        index + usize::from(forward)
    }

    /// The test of `find` after a walk (decompiled lines 104 to 157): a walk of four g nodes or more is a chain,
    /// unless it is closed with four g nodes. O(1).
    fn found_chain(&self, d_nodes: Vec<Id<DNode>>, g_nodes: Vec<Id<GNode>>) -> Option<FoundChain> {
        if g_nodes.len() <= 3 {
            return None;
        }
        let end = self.g_nodes[g_nodes[g_nodes.len() - 1]].identity_class;
        let closed = end > 0 && end == self.g_nodes[g_nodes[0]].identity_class;
        if closed && g_nodes.len() == 4 {
            return None;
        }
        Some(FoundChain {
            closed,
            d_nodes,
            g_nodes,
        })
    }

    /// `DCM2_chain_finder::find_chain(h, d_stack, g_stack, flag)` (0x637440): continue a walk through the bond `h`.
    /// O(n) in the points of the walk.
    ///
    /// The node `g` at the other end of `h` must be a point. `is_node` runs first, also for a point with the flag.
    /// A node ends the walk: the d node of `h` and `g` go on the stacks. A point with no flag goes on the stacks,
    /// gets the flag with its identicals, and the walk continues through each bond of its stack except the bond back.
    fn find_chain(
        &mut self,
        h: Id<Bond>,
        d_nodes: &mut Vec<Id<DNode>>,
        g_nodes: &mut Vec<Id<GNode>>,
        flags: &mut FinderFlags,
    ) {
        let back = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let g = self.bonds[back].g_node;
        if self.geometry(g).kind != GeometryKind::POINT {
            return;
        }
        let mut next = Vec::new();
        if self.chain_is_node(g, &mut next, Some(h), flags) {
            d_nodes.push(self.bonds[h].d_node);
            g_nodes.push(g);
        } else if !flags.nodes.contains(&g) {
            d_nodes.push(self.bonds[h].d_node);
            g_nodes.push(g);
            self.flag_active_identicals(g, &mut flags.nodes);
            while let Some(b) = next.pop() {
                if b != back {
                    self.find_chain(b, d_nodes, g_nodes, flags);
                }
            }
        }
    }

    /// `DCM2_chain_finder::is_node(g, stack, from)` (0x636db0): `true` if the point `g` is an end of the chains.
    /// `out` gets the bonds of the chains from `g`, and `from` is the bond of the walk on the node before. O(b) in the
    /// bonds, plus the trees of [`Self::chain_resolvable_tree`].
    ///
    /// 1. A fixed set (`fixed_set`), a set member (`my_set`), a resolving bias of 2, or the mask 0x20 of +488 makes a
    ///    node. `out` gets the
    ///    active DISTANCE bonds of the identicals, and the result is `true`.
    /// 2. Else the active DISTANCE bonds to a point go on a stack in the order of the list. With two or less, `out`
    ///    gets them all. With three or more, `out` does not get a bond to a free leaf: a point with one DISTANCE bond
    ///    to a point and resolvable trees on its other bonds.
    /// 3. A bond of the identicals that is not a DISTANCE bond to a point, and that does not start a resolvable
    ///    tree, makes a node. Else `out` must have one bond, or three or more.
    fn chain_is_node(
        &mut self,
        g: Id<GNode>,
        out: &mut Vec<Id<Bond>>,
        from: Option<Id<Bond>>,
        flags: &mut FinderFlags,
    ) -> bool {
        let node = &self.g_nodes[g];
        if self.fixed_set_node(g, None).is_some()
            || self.my_set(g).is_some()
            || self.resolving_bias_kind(g) == 2
            || node.flags & CHAIN_NODE_MASK != 0
        {
            self.store_active_bonds_of_kind(g, ConstraintKind::DISTANCE, None, out);
            return true;
        }
        let mut chain_bonds: Vec<Id<Bond>> = self
            .active_bonds(g)
            .into_iter()
            .filter(|&h| self.is_distance_to_point(h))
            .collect();
        if chain_bonds.len() <= 2 {
            while let Some(h) = chain_bonds.pop() {
                out.push(h);
            }
        } else {
            while let Some(h) = chain_bonds.pop() {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                if Some(pair) == from || !self.free_leaf(self.bonds[pair].g_node, flags) {
                    out.push(h);
                }
            }
        }
        let mut all = Vec::new();
        self.store_active_bonds(g, None, &mut all);
        let mut tree_failed = false;
        while let Some(h) = all.pop() {
            if !self.is_distance_to_point(h) {
                tree_failed |= !self.chain_resolvable_tree(h, flags);
            }
        }
        tree_failed || out.len() > 2 || out.len() == 1
    }

    /// The leaf test of `is_node` (decompiled lines 191 to 228): `true` if `other` is not fixed, has active bonds,
    /// has exactly one DISTANCE bond to a point, and each of its other bonds starts a resolvable tree. O(b).
    ///
    /// The walk follows the live list from its head, because a tree can move the bonds of `other`. Each tree is
    /// tested, also after a tree that is not resolvable.
    fn free_leaf(&mut self, other: Id<GNode>, flags: &mut FinderFlags) -> bool {
        if self.g_nodes[other].fixed == FixedState::FIXED {
            return false;
        }
        let mut count = self.g_nodes[other].bond_counts.0[0];
        if count <= 0 {
            return false;
        }
        let mut h = self.bond_lists[self.g_nodes[other].bonds]
            .head()
            .expect("a node with active bonds has a bond");
        let (mut points, mut trees) = (0, true);
        let mut i = 0;
        while i < count {
            if self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::DISTANCE {
                points += i32::from(self.geometry(self.other_node(h)).kind == GeometryKind::POINT);
            } else {
                trees &= self.chain_resolvable_tree(h, flags);
                count = self.g_nodes[other].bond_counts.0[0];
            }
            i += 1;
            h = self.bonds[h].links.next().expect("a bond of a list has a next bond");
        }
        points == 1 && trees
    }

    /// Return `true` for a DISTANCE bond (d +236 is 0) to a point (the geometry type of the other end is 0). O(1).
    fn is_distance_to_point(&self, h: Id<Bond>) -> bool {
        self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::DISTANCE
            && self.geometry(self.other_node(h)).kind == GeometryKind::POINT
    }

    /// `DCM2_chain_finder::resolvable_tree(h)` (0x636bb0): `true` if the node at the other end of `h`, with the nodes
    /// after it, can resolve without the node of `h`. A bond with the flag gives `false` at once. O(b⁵) in the
    /// bonds: the walk stops at the depth 5.
    ///
    /// The test makes the bonds of the tree passive, then activates them again in the reverse order. Thus each of
    /// these bonds goes to the head of its list, and the order of the lists changes. A result of `false` puts the
    /// flag on `h`.
    fn chain_resolvable_tree(&mut self, h: Id<Bond>, flags: &mut FinderFlags) -> bool {
        if flags.bonds.contains(&h) {
            return false;
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let mut passive = Vec::new();
        let result = self.resolvable_tree_rec(pair, &mut passive, 0, flags);
        while let Some(b) = passive.pop() {
            self.activate_bond(b);
        }
        if !result {
            flags.bonds.insert(h);
        }
        result
    }

    /// `DCM2_chain_finder::resolvable_tree_rec(h, stack, depth)` (0x6366e0) on the bond `h` of the node g. O(b⁵).
    ///
    /// A set member g asks its set (`my_set`): a set that is not resolvable gives `false` (and the flag on `h`), with
    /// no walk of the other bonds. Else `h` becomes passive and goes on `passive`.
    ///
    /// If g is not resolvable (slot 165 does not give 4), each other active bond of the identicals, from the top of
    /// the stack of `store_all_active`, must start a resolvable tree, and then g must be resolvable. Then `h` becomes
    /// passive and goes on `passive`. A result of `false` puts the flag on `h`. The depth 5 and a bond with the flag
    /// give `false` with no new flag.
    fn resolvable_tree_rec(
        &mut self,
        h: Id<Bond>,
        passive: &mut Vec<Id<Bond>>,
        depth: i32,
        flags: &mut FinderFlags,
    ) -> bool {
        if depth == TREE_DEPTH_LIMIT || flags.bonds.contains(&h) {
            return false;
        }
        let g = self.bonds[h].g_node;
        if let Some(set) = self.my_set(g) {
            // A set member asks its set, and the walk does not go through the member.
            if self.resolvable_code(set) != RESOLVABLE {
                flags.bonds.insert(h);
                return false;
            }
        } else if self.resolvable_code(g) != RESOLVABLE {
            let mut bonds = Vec::new();
            self.store_active_bonds(g, None, &mut bonds);
            while let Some(b) = bonds.pop() {
                if b == h {
                    continue;
                }
                let pair = self.bonds[b].pair.expect("a bond of a d node has a pair");
                if !self.resolvable_tree_rec(pair, passive, depth + 1, flags) {
                    flags.bonds.insert(h);
                    return false;
                }
            }
            if self.resolvable_code(g) != RESOLVABLE {
                flags.bonds.insert(h);
                return false;
            }
        }
        self.passify_bond(h);
        passive.push(h);
        true
    }

    /// `DCM2_g_node::fixed_set(h, null)` (0x5e6aa0 and 0x5e0780): the node itself if it is fixed (+140 is 0), else
    /// the first fixed node through the active identity bonds (bit 0 of d +296), except the bond `from`. O(n + b) in
    /// the identicals.
    #[must_use]
    pub fn fixed_set_node(&self, g: Id<GNode>, from: Option<Id<Bond>>) -> Option<Id<GNode>> {
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return Some(g);
        }
        for h in self.active_bonds(g) {
            if Some(h) == from || self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if let Some(fixed) = self.fixed_set_node(self.bonds[pair].g_node, Some(pair)) {
                return Some(fixed);
            }
        }
        None
    }

    /// `DCM2_g_node::store_all_active(type, stack, d)` (0x5ea880): push the active bonds of `g` with the constraint
    /// type `kind`, in the order of the list. An identity bond (bit 0 of d +296) with an active pair is not pushed:
    /// the function continues on the other node, without the d node of that bond. A bond to a node of the same
    /// identity class (+144, more than 0) is not pushed. O(n + b) in the identicals.
    pub(crate) fn store_active_bonds_of_kind(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        exclude: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 && !self.bonds[pair].passive {
                self.store_active_bonds_of_kind(other, kind, Some(d), out);
            } else if self.d_nodes[d].kind == kind && (class <= 0 || self.g_nodes[other].identity_class != class) {
                out.push(h);
            }
        }
    }

    /// `DCM2_g_node::store_all_active(type1, type2, stack, d)` (0x5eaf30): push the active bonds of `g` with the
    /// constraint type `kinds.0` or `kinds.1`, in the order of the list. Each identity bond (bit 0 of d +296) is not
    /// pushed: the function continues on the other node, without the d node of that bond. Unlike the form with one
    /// type (0x5ea880), the function does not read the pair of the identity bond. A bond to a node of the same
    /// identity class (+144, more than 0) is not pushed. O(n + b) in the identicals.
    pub(crate) fn store_active_bonds_of_kinds(
        &self,
        g: Id<GNode>,
        kinds: (ConstraintKind, ConstraintKind),
        exclude: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.store_active_bonds_of_kinds(other, kinds, Some(d), out);
            } else if (self.d_nodes[d].kind == kinds.1 || self.d_nodes[d].kind == kinds.0)
                && (class <= 0 || self.g_nodes[other].identity_class != class)
            {
                out.push(h);
            }
        }
    }

    /// `DCM2_g_node::store_all_active(stack, d)` (0x5e85d0): push the active bonds of `g` in the order of the list.
    /// The function continues on the other node of each identity bond (bit 0 of d +296), also with a passive pair,
    /// without the d node of that bond. A bond to a node of the same identity class (+144, more than 0) is not
    /// pushed. O(n + b) in the identicals.
    pub(crate) fn store_active_bonds(&self, g: Id<GNode>, exclude: Option<Id<DNode>>, out: &mut Vec<Id<Bond>>) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.store_active_bonds(other, Some(d), out);
            } else if class <= 0 || self.g_nodes[other].identity_class != class {
                out.push(h);
            }
        }
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, null, false)` (0x5efc50): flag `g`, and through each active
    /// identity bond (bit 0 of d +296), each node with no flag in the same way. O(n + b) in the identicals.
    pub(crate) fn flag_active_identicals(&self, g: Id<GNode>, nodes: &mut HashSet<Id<GNode>>) {
        nodes.insert(g);
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.other_node(h);
            if !nodes.contains(&other) {
                self.flag_active_identicals(other, nodes);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};

    /// A model: the system, and the g node and the d node of each application id.
    struct Model {
        /// The system
        s: System<TestApp>,
        /// The g node of each application id
        g: HashMap<usize, Id<GNode>>,
        /// The d node of each application id
        d: HashMap<usize, Id<DNode>>,
    }

    impl Model {
        /// Add the geometry and the dimensions (application id, type, value, and the two geometry ids), fix the ids
        /// of `fixed`. Then `partition()` writes the identity classes, and the steps of `prepare_for_resolve` before
        /// the chain finder run in the mode 1.
        fn new(geometry: &[(usize, Shape)], dims: &[(usize, DType, f64, usize, usize)], fixed: &[usize]) -> Self {
            let mut app = TestApp::default();
            app.shapes.extend(geometry.iter().copied());
            app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
            let mut s = System::new(app, 1.0e-8, 1000.0);
            let mut g = HashMap::new();
            for &(a, _) in geometry {
                g.insert(a, s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
            }
            let mut d = HashMap::new();
            for &(a, _, _, g1, g2) in dims {
                d.insert(a, s.add_d(AppPtr::from_addr(a), g[&g1], g[&g2]).expect("a dimension"));
            }
            for f in fixed {
                s.fix(g[f]);
            }
            assert!(s.partition());
            let p = s.owner[&s.g_nodes[g[&1]].links.list().expect("a node in a list")];
            assert!(s.evaluate_prepare(p, 6, &[]));
            s.pre_resolve(p);
            assert!(s.prune_overconstrained(p));
            Self { s, g, d }
        }

        /// The partition of the geometry id 1.
        fn partition(&self) -> Id<Partition> {
            self.s.owner[&self.s.g_nodes[self.g[&1]].links.list().expect("a node in a list")]
        }

        /// The application id of a g node.
        fn g_name(&self, node: Id<GNode>) -> usize {
            *self
                .g
                .iter()
                .find(|&(_, &n)| n == node)
                .expect("a g node of the model")
                .0
        }

        /// The application id of a d node.
        fn d_name(&self, node: Id<DNode>) -> usize {
            *self
                .d
                .iter()
                .find(|&(_, &n)| n == node)
                .expect("a d node of the model")
                .0
        }

        /// The application ids of the d nodes of the bond list of a g node, from the head.
        fn bond_names(&self, id: usize) -> Vec<usize> {
            let s = &self.s;
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[self.g[&id]].bonds)
                .into_iter()
                .map(|h| self.d_name(s.bonds[h].d_node))
                .collect()
        }

        /// Run the walks of the chain finder, and give the application ids of the g nodes and the d nodes of the
        /// first walk.
        fn find(&mut self) -> Option<(bool, Vec<usize>, Vec<usize>)> {
            let p = self.partition();
            let mut walks = Vec::new();
            self.s.chain_walks(p, |_, chain| walks.push(chain));
            let chain = walks.into_iter().next()?;
            let g_nodes = chain.g_nodes.iter().map(|&n| self.g_name(n)).collect();
            let d_nodes = chain.d_nodes.iter().map(|&n| self.d_name(n)).collect();
            Some((chain.closed, g_nodes, d_nodes))
        }
    }

    /// A point with an application id.
    const fn point(a: usize, x: f64, y: f64) -> (usize, Shape) {
        (a, Shape::Point([x, y]))
    }

    /// A DISTANCE dimension between two geometry ids.
    const fn distance(a: usize, g1: usize, g2: usize) -> (usize, DType, f64, usize, usize) {
        (a, DType::Distance, 2.0, g1, g2)
    }

    /// The chain F-P1-P2 of `comsol_drag` and `r5_chain`: the walk has three g nodes, thus no chain.
    #[test]
    fn a_walk_of_three_points_makes_no_chain() {
        let geometry = [point(1, 0.0, 0.0), point(2, 1.5, 0.2), point(3, 3.2, 0.5)];
        let mut m = Model::new(&geometry, &[distance(10, 1, 2), distance(11, 2, 3)], &[1]);
        assert_eq!(m.find(), None);
    }

    /// The chain F-P1-P2-P3 of `k6_chain_four`: the walk starts at a node of `unknown_list` and has four g nodes.
    /// The g nodes and the d nodes are in the order of the chain.
    #[test]
    fn a_walk_of_four_points_is_an_open_chain() {
        let geometry = [
            point(1, 0.0, 0.0),
            point(2, 1.5, 0.2),
            point(3, 3.2, 0.5),
            point(4, 4.5, 1.5),
        ];
        let dims = [distance(10, 1, 2), distance(11, 2, 3), distance(12, 3, 4)];
        let mut m = Model::new(&geometry, &dims, &[1]);
        let (closed, g_nodes, d_nodes) = m.find().expect("a chain");
        assert!(!closed);
        let forward = (vec![1, 2, 3, 4], vec![10, 11, 12]);
        let backward = (vec![4, 3, 2, 1], vec![12, 11, 10]);
        assert!(
            (g_nodes.clone(), d_nodes.clone()) == forward || (g_nodes.clone(), d_nodes.clone()) == backward,
            "{g_nodes:?} {d_nodes:?}"
        );
    }

    /// `find` makes one chain g node for the chain F-P1-P2-P3 of `k6_chain_four`, at the head of `unknown_list`. The
    /// members are the walk in the reverse order, and the d nodes connect them. The two ends get the mask 0x2000,
    /// and the inner members get 0x4000. Each member holds the chain in its chain array.
    #[test]
    fn find_makes_a_chain_g_node_at_the_head_of_the_unknown_list() {
        let geometry = [
            point(1, 0.0, 0.0),
            point(2, 1.5, 0.2),
            point(3, 3.2, 0.5),
            point(4, 4.5, 1.5),
        ];
        let dims = [distance(10, 1, 2), distance(11, 2, 3), distance(12, 3, 4)];
        let mut m = Model::new(&geometry, &dims, &[1]);
        let p = m.partition();
        let (_, walk_g, walk_d) = m.find().expect("a walk");
        let made = m.s.chain_finder_find(p);
        assert_eq!(made.len(), 1);
        let chain = made[0];
        let unknown = m.s.partitions[p].unknown;
        assert_eq!(m.s.g_lists[unknown].head(), Some(chain));
        assert_eq!(m.s.geometry(chain).kind, GeometryKind::CHAIN);
        assert!(m.s.geometry(chain).internal);
        let data = m.s.g_nodes[chain].chain.clone().expect("chain data");
        let members: Vec<usize> = data.members.iter().map(|&n| m.g_name(n)).collect();
        let d_nodes: Vec<usize> = data.d_nodes.iter().map(|&n| m.d_name(n)).collect();
        assert_eq!((&members, &d_nodes), (&walk_g, &walk_d), "the members are the walk");
        assert_eq!(data.end_roots, [-1, -1]);
        for (i, &id) in members.iter().enumerate() {
            let node = &m.s.g_nodes[m.g[&id]];
            let mask = if i == 0 || i == 3 { CHAIN_END } else { CHAIN_INNER };
            assert_eq!(node.flags & (CHAIN_END | CHAIN_INNER), mask, "the mask of member {id}");
            assert_eq!(node.chains, [chain], "the chains of member {id}");
        }
    }

    /// The model of `k6_chain_four` with its chain g node.
    fn chain_four() -> (Model, Id<GNode>) {
        let geometry = [
            point(1, 0.0, 0.0),
            point(2, 1.5, 0.2),
            point(3, 3.2, 0.5),
            point(4, 4.5, 1.5),
        ];
        let dims = [distance(10, 1, 2), distance(11, 2, 3), distance(12, 3, 4)];
        let mut m = Model::new(&geometry, &dims, &[1]);
        let p = m.partition();
        let chain = m.s.chain_finder_find(p)[0];
        (m, chain)
    }

    /// The free end P3 has one active bond, thus the chain is resolvable (4) at the level 4. The s index is the sum
    /// of the three distances, 6.0, in the case 4.
    #[test]
    fn a_chain_with_a_free_end_is_resolvable_at_the_level_4() {
        let (mut m, chain) = chain_four();
        assert_eq!(m.s.chain_resolvable(chain), 4);
        assert_eq!(m.s.resolvable_code(chain), 4);
        let p = m.partition();
        assert_eq!(m.s.mark_resolved(p, chain, true, true), 4);
        let s = m.s.calculate_s_index(chain);
        assert_eq!((s.value, s.case), (6.0, crate::resolve::s_index::SIndexCase::LARGE));
    }

    /// `should_be_computed` (0x2d6ad0) of two free ends with one active bond each: `false` with no drag. If the
    /// DISTANCE of the first end is a minimum d node (slot 122), the result is `true`.
    #[test]
    fn a_minimum_distance_at_the_end_makes_the_end_computed() {
        let geometry = [
            point(1, 0.0, 0.0),
            point(2, 1.5, 0.2),
            point(3, 3.2, 0.5),
            point(4, 4.5, 1.5),
        ];
        let dims = [distance(10, 1, 2), distance(11, 2, 3), distance(12, 3, 4)];
        let mut m = Model::new(&geometry, &dims, &[]);
        let (first, last) = (m.g[&1], m.g[&4]);
        assert_eq!(m.s.g_nodes[first].bond_counts.0[0], 1);
        assert_eq!(m.s.g_nodes[last].bond_counts.0[0], 1);
        assert!(!m.s.should_be_computed(first, last));
        m.s.minimum_d_nodes.insert(m.d[&10]);
        assert!(m.s.should_be_computed(first, last));
        assert!(
            !m.s.should_be_computed(last, first),
            "the bond of the last end is not a minimum"
        );
    }

    /// The inner members resolve with the root number −1 and the chain as their computing object. The internal d
    /// node connects the two ends with the length between them, and it is in `system_dimension_list`.
    #[test]
    fn the_resolve_of_the_members_and_the_internal_d_node() {
        let (mut m, chain) = chain_four();
        let p = m.partition();
        let unknown = m.s.partitions[p].unknown;
        m.s.resolve_chain_members(p, chain, unknown);
        let members = m.s.chain_data(chain).members.clone();
        for &x in &members[1..3] {
            assert_eq!(m.s.g_nodes[x].root_number, -1);
            assert_eq!(m.s.g_nodes[x].computing_object, Some(chain));
        }
        assert_eq!(m.s.g_nodes[members[0]].computing_object, None);
        let d = m.s.make_chain_d_node(p, chain);
        assert_eq!(m.s.chain_data(chain).d_node, Some(d));
        let node = &m.s.d_nodes[d];
        assert_eq!((node.kind, node.rows), (ConstraintKind::DISTANCE, 1));
        assert_eq!(node.data.value(), d3u::geom::Vec2::new(4.5, 1.5).length());
        let ends: Vec<Id<GNode>> = node.bonds.iter().map(|&h| m.s.bonds[h].g_node).collect();
        assert_eq!(ends, [members[0], members[3]]);
        let list = m.s.partitions[p].system_dimensions;
        assert_eq!(m.s.d_lists[list].head(), Some(d));
    }

    /// The compute of the resolved chain of `k6_chain_four`: the free end P3 stays (its distance to F is less than
    /// the sum 6.0), and P1 and P2 move onto the circles of the distances 2.0. The internal d node holds the
    /// length between the ends.
    #[test]
    fn the_compute_of_the_chain_moves_the_inner_members() {
        let (mut m, chain) = chain_four();
        let p = m.partition();
        let unknown = m.s.partitions[p].unknown;
        assert!(m.s.resolve_node(p, chain, unknown));
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert!(m.s.chain_compute(chain, &args));
        let data = m.s.chain_data(chain).clone();
        let view = m.s.bond_globals().view;
        let position = |s: &System<TestApp>, g| s.bond_geometry(g).value(&view);
        for pair in data.members.windows(2) {
            let length = (position(&m.s, pair[1]) - position(&m.s, pair[0])).length();
            assert!((length - 2.0).abs() < 1e-12, "{length}");
        }
        assert_eq!(position(&m.s, m.g[&4]), d3u::geom::Vec2::new(4.5, 1.5));
        let d = data.d_node.expect("the internal d node");
        assert_eq!(m.s.d_nodes[d].data.value(), d3u::geom::Vec2::new(4.5, 1.5).length());
    }

    /// `recompute_chain` (0x2d9330) of the last chance: the internal d node becomes passive, the compute moves the
    /// inner members as slot 185 does, and the end roots keep their values after the compute.
    #[test]
    fn the_recompute_of_a_chain_keeps_the_end_roots() {
        let (mut m, chain) = chain_four();
        let p = m.partition();
        let unknown = m.s.partitions[p].unknown;
        assert!(m.s.resolve_node(p, chain, unknown));
        m.s.chain_data_mut(chain).end_roots = [-1, 3];
        let d = m.s.chain_data(chain).d_node.expect("the internal d node");
        assert!(m.s.recompute_chain(chain, true, false));
        assert_eq!(m.s.chain_data(chain).end_roots, [-1, 3]);
        let [b0, b1] = m.s.d_nodes[d].bonds;
        assert!(m.s.bonds[b0].passive && m.s.bonds[b1].passive);
        let data = m.s.chain_data(chain).clone();
        let view = m.s.bond_globals().view;
        let position = |s: &System<TestApp>, g| s.bond_geometry(g).value(&view);
        for pair in data.members.windows(2) {
            let length = (position(&m.s, pair[1]) - position(&m.s, pair[0])).length();
            assert!((length - 2.0).abs() < 1e-12, "{length}");
        }
    }

    /// `computed_end_on_line_root` with two ends on one line: 1 if the end is in the direction of the line from the
    /// other end, else 2. With no COINCIDENT bond, 0.
    #[test]
    fn the_root_of_an_end_on_a_line() {
        for (x, root) in [(4.5, 1), (-4.5, 2)] {
            let geometry = [
                point(1, 0.0, 0.0),
                point(2, x, 0.0),
                point(3, 1.0, 3.0),
                (5, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            ];
            let dims = [
                (10, DType::Coincident, 0.0, 1, 5),
                (11, DType::Coincident, 0.0, 2, 5),
                distance(12, 1, 3),
            ];
            let m = Model::new(&geometry, &dims, &[1]);
            assert_eq!(m.s.computed_end_on_line_root(m.g[&2], m.g[&1]), root, "x = {x}");
            assert_eq!(m.s.computed_end_on_line_root(m.g[&3], m.g[&1]), 0);
        }
    }

    /// `DCM2_chain_g_node::move_to_unknown_list` (0x2d6930): the members go to the unknown list before the chain. A
    /// member of the resolved list stays there.
    #[test]
    fn the_move_of_a_chain_moves_its_members() {
        let (mut m, chain) = chain_four();
        let p = m.partition();
        let (unknown, unresolved) = (m.s.partitions[p].unknown, m.s.partitions[p].unresolved);
        let data = m.s.chain_data(chain).clone();
        for &g in &data.members {
            move_to_list(&mut m.s.g_nodes, &mut m.s.g_lists, g, Some(unresolved), None);
        }
        move_to_list(&mut m.s.g_nodes, &mut m.s.g_lists, chain, Some(unresolved), None);
        let resolved = m.s.partitions[p].resolved;
        move_to_list(
            &mut m.s.g_nodes,
            &mut m.s.g_lists,
            data.members[0],
            Some(resolved),
            None,
        );
        m.s.move_to_unknown_list(p, chain, unknown);
        let mut expected = vec![chain];
        expected.extend(data.members[1..].iter().rev());
        assert_eq!(nodes_of(&m.s.g_nodes, &m.s.g_lists, unknown), expected);
        assert_eq!(m.s.g_nodes[data.members[0]].links.list(), Some(resolved));
    }

    /// The erase of the variable g node and of the chain g node: the two leave the resolved list and the arena.
    #[test]
    fn the_erase_of_the_chain_and_of_its_variable() {
        let (mut m, chain) = chain_four();
        let p = m.partition();
        let unknown = m.s.partitions[p].unknown;
        assert!(m.s.resolve_node(p, chain, unknown));
        let v = m.s.chain_data(chain).variable.expect("the variable g node");
        m.s.erase_chain_node(v);
        m.s.erase_chain_node(chain);
        assert!(!m.s.g_nodes.contains(v) && !m.s.g_nodes.contains(chain));
        let resolved = nodes_of(&m.s.g_nodes, &m.s.g_lists, m.s.partitions[p].resolved);
        assert_eq!(resolved, [m.g[&4], m.g[&2], m.g[&3]]);
    }

    /// The chain F1-P1-P2-F2 with two fixed ends, and a free point Q with a distance to F1 if `leaf` is set.
    fn two_fixed_ends(leaf: bool) -> (Model, Id<GNode>) {
        let mut geometry = vec![
            point(1, 0.0, 0.0),
            point(2, 1.5, 0.2),
            point(3, 3.2, 0.5),
            point(4, 4.5, 1.5),
        ];
        let mut dims = vec![distance(10, 1, 2), distance(11, 2, 3), distance(12, 3, 4)];
        if leaf {
            geometry.push(point(5, -1.0, 1.0));
            dims.push(distance(13, 1, 5));
        }
        let mut m = Model::new(&geometry, &dims, &[1, 4]);
        let p = m.partition();
        let made = m.s.chain_finder_find(p);
        assert_eq!(made.len(), 1);
        (m, made[0])
    }

    /// With two fixed ends, no end is a free end: the chain is resolvable at the level 2. A second chain of the same
    /// members with a larger depth and no status 11 makes the first chain not resolvable (`unresolved_chain`).
    #[test]
    fn a_chain_with_two_fixed_ends_is_at_the_level_2() {
        let (mut m, chain) = two_fixed_ends(false);
        let p = m.partition();
        let members = m.s.chain_data(chain).members.clone();
        assert!(!m.s.chain_has_resolvable(members[0], members[1]));
        assert!(!m.s.unresolved_chain(members[0], chain));
        assert_eq!(m.s.chain_resolvable(chain), 4);
        assert_eq!(m.s.mark_resolved(p, chain, true, true), 2);
        let data = m.s.chain_data(chain).clone();
        let other = m.s.make_chain_node(p, &data.d_nodes, &data.members);
        m.s.g_nodes[other].depth = 5;
        assert!(m.s.unresolved_chain(members[0], chain));
        assert_eq!(m.s.chain_resolvable(chain), 0);
        assert_eq!(m.s.mark_resolved(p, chain, true, true), 0);
    }

    /// The free point Q with one distance to the end F1 is resolvable, thus the chain is not resolvable
    /// (`has_resolvable`).
    #[test]
    fn a_resolvable_partner_of_an_end_blocks_the_chain() {
        let (mut m, chain) = two_fixed_ends(true);
        let members = m.s.chain_data(chain).members.clone();
        let f1 = m.g[&1];
        let neighbour = if members[0] == f1 { members[1] } else { members[2] };
        assert!(m.s.chain_has_resolvable(f1, neighbour));
        assert_eq!(m.s.chain_resolvable(chain), 0);
    }

    /// `find` sends the closed walk 1-2-3-4-1 of the square of `k6_square` to `split_closed_chain`. The four distances
    /// are equal, thus the split is at the item 2 from the top: the chains 1-4-3 and 3-2-1, at the head of the unknown
    /// list in the order of their creation. The two ends 1 and 3 are in the two chains.
    #[test]
    fn find_divides_the_square_into_two_chains() {
        let square = [
            point(1, 0.0, 0.0),
            point(2, 2.0, 0.1),
            point(3, 2.2, 2.1),
            point(4, 0.1, 1.9),
        ];
        let dims = [
            distance(10, 1, 2),
            distance(11, 2, 3),
            distance(12, 3, 4),
            distance(13, 4, 1),
        ];
        let mut m = Model::new(&square, &dims, &[1]);
        let p = m.partition();
        let made = m.s.chain_finder_find(p);
        assert_eq!(made.len(), 2);
        let unknown = m.s.partitions[p].unknown;
        assert_eq!(nodes_of(&m.s.g_nodes, &m.s.g_lists, unknown)[..2], made[..]);
        let names = |chain: Id<GNode>| -> (Vec<usize>, Vec<usize>) {
            let data = m.s.chain_data(chain);
            (
                data.members.iter().map(|&g| m.g_name(g)).collect(),
                data.d_nodes.iter().map(|&d| m.d_name(d)).collect(),
            )
        };
        let (a, b) = (names(made[0]), names(made[1]));
        let forward = (vec![1, 2, 3], vec![10, 11], vec![3, 4, 1], vec![12, 13]);
        let backward = (vec![1, 4, 3], vec![13, 12], vec![3, 2, 1], vec![11, 10]);
        let found = (a.0, a.1, b.0, b.1);
        assert!(found == forward || found == backward, "{found:?}");
        assert_eq!(m.s.g_nodes[m.g[&1]].chains, made);
        assert_eq!(m.s.g_nodes[m.g[&3]].chains, made);
    }

    /// The resolve stage of the square of `k6_square`. A member of a chain that is not `RESOLVED` is not resolvable
    /// (the gate of +248 in `DCM2_g_node_data::resolvable`), thus the two chains resolve first. The resolved list is
    /// [1, 3, v, 2, v, chain, 4, chain] from the head, as the original measures (`the_chains_of_the_original` of
    /// `dcm-oracle`).
    #[test]
    fn the_chains_of_the_square_resolve_first() {
        let square = [
            point(1, 0.0, 0.0),
            point(2, 2.0, 0.1),
            point(3, 2.2, 2.1),
            point(4, 0.1, 1.9),
        ];
        let dims = [
            distance(10, 1, 2),
            distance(11, 2, 3),
            distance(12, 3, 4),
            distance(13, 4, 1),
        ];
        let mut m = Model::new(&square, &dims, &[1]);
        let p = m.partition();
        m.s.chain_finder_find(p);
        for id in [2, 3, 4] {
            assert_eq!(m.s.resolvable_code(m.g[&id]), 0, "the member {id}");
        }
        assert!(m.s.resolve_more(p, false));
        let name = |m: &Model, g: Id<GNode>| m.g.iter().find(|&(_, &n)| n == g).map_or(0, |(&a, _)| a);
        let resolved = nodes_of(&m.s.g_nodes, &m.s.g_lists, m.s.partitions[p].resolved);
        let names: Vec<usize> = resolved.iter().map(|&g| name(&m, g)).collect();
        assert_eq!(names, [1, 3, 0, 2, 0, 0, 4, 0]);
    }

    /// The resolve of the chain of `k6_chain_four`. The original measures the resolved list [1, 4, v, 2, 3, chain]
    /// from the head (`the_chains_of_the_original` of `dcm-oracle`). Here only the chain resolves: the free end P3 and
    /// the variable g node are at the head of the resolved list, and the fixed end F is at the head of the unknown
    /// list. The internal d node is passive, with the status 11, the readout bit, and an internal source.
    #[test]
    fn the_resolve_of_the_chain_makes_the_variable_and_resolves_the_free_end() {
        let (mut m, chain) = chain_four();
        let p = m.partition();
        let unknown = m.s.partitions[p].unknown;
        let counter = m.s.partitions[p].plan.identity_count;
        assert!(m.s.resolve_node(p, chain, unknown));
        let data = m.s.chain_data(chain).clone();
        let (free, fixed) = (m.g[&4], m.g[&1]);
        assert_eq!(data.members[0], free, "the walk starts at the free end");
        let v = data.variable.expect("the chain has a variable g node");
        let resolved = nodes_of(&m.s.g_nodes, &m.s.g_lists, m.s.partitions[p].resolved);
        assert_eq!(resolved, [free, v, data.members[2], data.members[1], chain]);
        assert_eq!(m.s.g_lists[unknown].head(), Some(fixed));
        assert_eq!(data.end_roots, [0, -1]);
        let node = &m.s.g_nodes[v];
        assert_eq!(m.s.geometry(v).kind, GeometryKind::NUMBER);
        assert_eq!((node.root_number, node.computing_object), (-1, Some(chain)));
        assert_eq!(node.flags & (CHAIN_END | CHAIN_INNER), CHAIN_END | CHAIN_INNER);
        assert_eq!(node.identity_class, counter + 1);
        let node = &m.s.g_nodes[free];
        assert_eq!((node.root_number, node.computing_object), (-1, Some(chain)));
        let d = data.d_node.expect("the internal d node");
        assert_eq!(m.s.variable_data(v).d_node, d);
        assert!(m.s.d_nodes[d].bonds.iter().all(|&h| m.s.bonds[h].passive));
        assert_eq!(m.s.d_nodes[d].s_status[0], 11);
        let dimension = &m.s.d_nodes[d].data;
        assert_eq!(dimension.flags & 0x0040_0000, 0x0040_0000);
        assert_eq!(dimension.internal_source, Some(dimension.value));
        assert_eq!(dimension.value, d3u::geom::Vec2::new(4.5, 1.5).length());
        assert_eq!(m.s.computed_end_on_line_root(free, fixed), 0);
        assert!(m.s.variable_compute(v));
    }

    /// The chain F-P1-H-P3-P4 with a leaf A that has a distance only to H. H has three DISTANCE bonds to points, but
    /// the bond to the free leaf A is not a bond of the chains. Thus H is not a node, and the walk goes through H.
    #[test]
    fn a_free_leaf_does_not_make_a_node() {
        let geometry = [
            point(1, 0.0, 0.0),
            point(2, 1.5, 0.2),
            point(3, 3.2, 0.5),
            point(4, 4.5, 1.5),
            point(5, 6.0, 1.0),
            point(6, 3.0, 2.5),
        ];
        let dims = [
            distance(10, 1, 2),
            distance(11, 2, 3),
            distance(12, 3, 4),
            distance(13, 4, 5),
            distance(14, 3, 6),
        ];
        let mut m = Model::new(&geometry, &dims, &[1]);
        let (closed, g_nodes, d_nodes) = m.find().expect("a chain");
        assert!(!closed);
        let forward = (vec![1, 2, 3, 4, 5], vec![10, 11, 12, 13]);
        let backward = (vec![5, 4, 3, 2, 1], vec![13, 12, 11, 10]);
        let found = (g_nodes, d_nodes);
        assert!(found == forward || found == backward, "{found:?}");
    }

    /// The triangle of `k6_triangle` gives a closed walk of four g nodes, which makes nothing. The square of
    /// `k6_square` gives a closed walk of five g nodes from the fixed point, for `split_closed_chain`.
    #[test]
    fn a_closed_walk_needs_five_g_nodes() {
        let triangle = [point(1, 0.0, 0.0), point(2, 3.0, 0.2), point(3, 1.2, 2.5)];
        let dims = [distance(10, 1, 2), distance(11, 2, 3), distance(12, 3, 1)];
        assert_eq!(Model::new(&triangle, &dims, &[1]).find(), None);
        let square = [
            point(1, 0.0, 0.0),
            point(2, 2.0, 0.1),
            point(3, 2.2, 2.1),
            point(4, 0.1, 1.9),
        ];
        let dims = [
            distance(10, 1, 2),
            distance(11, 2, 3),
            distance(12, 3, 4),
            distance(13, 4, 1),
        ];
        let (closed, g_nodes, d_nodes) = Model::new(&square, &dims, &[1]).find().expect("a closed chain");
        assert!(closed);
        assert_eq!((g_nodes[0], g_nodes[4], d_nodes.len()), (1, 1, 4));
    }

    /// The model of `k6_point_line_distance`: the bond of point 3 to the line starts tree tests. The tests make the
    /// bond to the line passive and active again, thus it goes to the head of the bond list of 3. The list probe
    /// `k6_point_line_distance` of `dcm-oracle` measures the same order after `prepare_for_resolve`.
    #[test]
    fn the_tree_tests_move_the_bonds_to_the_head() {
        let geometry = [
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            point(2, 2.0, 3.0),
            point(3, 5.0, 0.5),
        ];
        let dims = [
            (10, DType::Distance, 4.0, 2, 1),
            (11, DType::Coincident, 0.0, 3, 1),
            (12, DType::Distance, 6.0, 2, 3),
        ];
        let mut m = Model::new(&geometry, &dims, &[1]);
        assert_eq!(m.bond_names(3), [12, 11]);
        assert_eq!(m.find(), None);
        assert_eq!(m.bond_names(3), [11, 12]);
        assert_eq!(m.bond_names(2), [10, 12]);
    }
}
