//! `DCM2_pattern_tree` (constructor 0x800080): the trees of the ends of the pattern stars of one pattern node, with the
//! multiplier of each node from the root of its tree (task B.4).
//!
//! The rules of `prune_overconstrained` (0x644410) make a tree on the stack, read it, and destroy it at the end of the
//! rule. Thus the tree is a value of the port and not a part of the system state.
//!
//! Measured with `gdb` in `x2_comsol_pattern` (each call of the scenario, also from the other rules):
//!
//! - `generate` (0x7ffef0): the slots 304 and 303 of each star d node give `true` (176 calls each). The goth of a star
//!   is always in the tree already (`add_tree` of a goth has no call).
//! - `collect_neighbours` (0x7fe710): the identity bonds (bit 0 of d +296) give 250 pushes, the pattern stars give 306
//!   pushes. A PARALLEL of a node with `angle_only` (slot 113) does not occur: slot 113 gives `false` 255 times.
//! - `add_tree` (0x7ff730): 306 tree nodes, all points and lines with a positive identity class (+144). The hash table
//!   has no resize.

use std::collections::{HashMap, HashSet};

use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::{DNode, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// Bit 0 of d +296: an identity bond.
const D_IDENTITY: u32 = 1;
/// The first size of `DCM2_hash_table<int, DCM2_pattern_tree_node*>` (`resize(0)`, 0x800bb0): the first value of the
/// table `primes` at 0xba2de0 (23, 53, 113, ...).
const FIRST_TABLE_SIZE: usize = 23;

/// One node of a pattern tree (`DCM2_pattern_tree_node`, 48 bytes from the heap of the tree at +40).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct TreeNode {
    /// The g node (+16)
    pub(crate) g: Id<GNode>,
    /// The root of the tree of the node (+32): the argument of `add_tree`
    pub(crate) root: Id<GNode>,
    /// The multiplier from the root (+40)
    pub(crate) mult: i32,
    /// The alignment sign from the root (+44). `None` where the port does not have `parallel_alignment_sign`
    /// (0x3b9a30) of a directed node: refer to [`PatternTree::sign`].
    sign: Option<i32>,
}

/// The filter of a pattern tree (+88): a function of the geometry type of a g node. A node that the filter rejects does
/// not go into the tree.
pub(crate) type TreeFilter = fn(GeometryKind) -> bool;

/// `only_points(g)` (0x7c11a0 and 0x362c10): the geometry type 0. O(1).
pub(crate) fn only_points(kind: GeometryKind) -> bool {
    kind == GeometryKind::POINT
}

/// `only_circles(g)` (0x7c1150): the geometry types 2 and 12. O(1).
pub(crate) fn only_circles(kind: GeometryKind) -> bool {
    kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE
}

/// `points_and_circles(g)` (0x7c11c0): the geometry types 0, 2, and 12 (`(t & ~2) == 0 || t == 12`). O(1).
pub(crate) fn points_and_circles(kind: GeometryKind) -> bool {
    kind.0 & !2 == 0 || kind == GeometryKind::FIXED_RADIUS_CIRCLE
}

/// A `DCM2_pattern_tree` with the arguments `(pattern, true, true, false, filter)`, as `DCM2_pattern_diamonds`
/// (0x7e2030) makes it with no filter, `DCM2_identical_pattern_diamonds` (0x7dfe80) with [`only_points`], and
/// `DCM2_imply_equal_radius_pattern_diamonds` (0x7d85a0) with [`points_and_circles`].
///
/// The hash table at +64 has the identity class (+144) of a g node as its key. An insert goes to the head of its
/// bucket. Thus `find` gives the last node with the key, because the port has no resize (refer to [`Self::insert`]).
#[derive(Clone, Debug)]
pub(crate) struct PatternTree {
    /// The pattern node (+0)
    pub(crate) pattern: Id<GNode>,
    /// The filter (+88), or `None` for a tree with no filter
    filter: Option<TreeFilter>,
    /// The nodes in the sequence of the list from the head (+8)
    pub(crate) nodes: Vec<TreeNode>,
    /// The hash table (+64): for each key, the indices of its nodes in the sequence of the inserts
    table: HashMap<i32, Vec<usize>>,
    /// The `DCM2_flagged_g_nodes` at +48: the nodes of the tree and their identicals (`push_identicals`)
    in_tree: HashSet<Id<GNode>>,
    /// The `DCM2_flagged_nodes` at +56: the nodes that a walk pushed (`DCM2_flagged_nodes_base::push`)
    pushed: HashSet<Id<GNode>>,
}

impl PatternTree {
    /// The node of the key `class`: `DCM2_pattern_tree::find` (0x7fe4d0). O(1).
    fn find(&self, class: i32) -> Option<&TreeNode> {
        self.table
            .get(&class)
            .and_then(|indices| indices.last())
            .map(|&i| &self.nodes[i])
    }

    /// `DCM2_pattern_tree::mult(a, b, &m, null)` (0x7fe1e0) with the identity classes `ca` of a and `cb` of b: the
    /// multiplier m from a to b, or `None` if the result is `false`. O(1).
    ///
    /// Two nodes in one positive identity class give 0. Else the two nodes must be in the table and have the same
    /// root, and m is the multiplier of b minus the multiplier of a.
    pub(crate) fn mult(&self, ca: i32, cb: i32) -> Option<i32> {
        if ca > 0 && ca == cb {
            return Some(0);
        }
        let (a, b) = (self.find(ca)?, self.find(cb)?);
        (a.root == b.root).then(|| b.mult.wrapping_sub(a.mult))
    }

    /// `DCM2_pattern_tree::mult(it, b, &m, null)` (0x7fe2d0) with the tree node `it` (an index into [`Self::nodes`]),
    /// the identity class `ca` of its g node, and the identity class `cb` of b: the multiplier m from the node of `it`
    /// to b, or `None` if the result is `false`. O(1).
    ///
    /// The function differs from [`Self::mult`] in its first node: it is the node of `it`, and not the node that the
    /// hash table gives for `ca`.
    pub(crate) fn mult_from(&self, it: usize, ca: i32, cb: i32) -> Option<i32> {
        let a = &self.nodes[it];
        if ca > 0 && ca == cb {
            return Some(0);
        }
        let b = self.find(cb)?;
        (a.root == b.root).then(|| b.mult.wrapping_sub(a.mult))
    }

    /// `DCM2_pattern_tree::mult(it, jt, &m, null)` (0x7fe430) with the two tree nodes `i` and `j` (indices into
    /// [`Self::nodes`]): the multiplier m from the node of `i` to the node of `j`, or `None` if the result is `false`.
    /// O(1).
    ///
    /// Two g nodes in one positive identity class (+144) give 0. Else the two tree nodes must have the same root, and
    /// m is the multiplier of `j` minus the multiplier of `i`.
    pub(crate) fn mult_nodes(&self, i: usize, j: usize, g_nodes: &crate::model::arena::Arena<GNode>) -> Option<i32> {
        let (a, b) = (&self.nodes[i], &self.nodes[j]);
        let class = g_nodes[a.g].identity_class;
        if class > 0 && g_nodes[b.g].identity_class == class {
            return Some(0);
        }
        (a.root == b.root).then(|| b.mult.wrapping_sub(a.mult))
    }

    /// `DCM2_pattern_tree::contains(g)` (0x7fe150) with the identity class `class` of g: the hash table has a node for
    /// the key. O(1).
    pub(crate) fn contains(&self, class: i32) -> bool {
        self.find(class).is_some()
    }

    /// `true` if the filter of the tree takes a node of the type `kind`, or if the tree has no filter. O(1).
    fn takes(&self, kind: GeometryKind) -> bool {
        self.filter.is_none_or(|filter| filter(kind))
    }

    /// The alignment sign (+44) of the node of the key `class`. O(1).
    ///
    /// The callers of the port do not read it: `DCM2_pattern_diamonds` gives null for the last argument of each call
    /// of `mult`. The function is for the unit tests and for the rules that read it.
    ///
    /// # Panics
    ///
    /// For a sign that comes from `parallel_alignment_sign` (0x3b9a30) of a directed node, which reads the type classes
    /// (task B.4).
    #[cfg(test)]
    pub(crate) fn sign(&self, class: i32) -> Option<i32> {
        self.find(class).map(|node| {
            node.sign.unwrap_or_else(|| {
                panic!("the sign of a pattern tree node from parallel_alignment_sign (0x3b9a30) comes with task B.4")
            })
        })
    }

    /// Insert a node into the list and the hash table of the tree (0x7ff8b0 thru 0x7ffa13 of `add_tree`). O(1).
    ///
    /// # Panics
    ///
    /// If the count of the table is 23 or more: the resize of the table (0x800bb0) can change the sequence of the
    /// nodes of one key, and no scenario gives it (task B.4).
    fn insert(&mut self, node: TreeNode, class: i32) {
        assert!(
            self.nodes.len() < FIRST_TABLE_SIZE,
            "the resize (0x800bb0) of the hash table of a DCM2_pattern_tree comes with task B.4"
        );
        self.table.entry(class).or_default().push(self.nodes.len());
        self.nodes.push(node);
    }
}

/// The product of two alignment signs. A product with the sign 0 is 0 also if the other sign is not known. O(1).
fn sign_product(a: Option<i32>, b: Option<i32>) -> Option<i32> {
    match (a, b) {
        (Some(0), _) | (_, Some(0)) => Some(0),
        (Some(x), Some(y)) => Some(x.wrapping_mul(y)),
        _ => None,
    }
}

/// A neighbour of `collect_neighbours`: the node, the multiplier step, and the alignment sign step.
type Neighbour = (Id<GNode>, i32, Option<i32>);

impl<F: Application> System<F> {
    /// `DCM2_pattern_tree::DCM2_pattern_tree(pattern, true, true, false, null)` (0x800080) with `generate` (0x7ffef0):
    /// [`Self::pattern_tree_with`] with no filter. O(n + b) for the n nodes and b bonds of the trees.
    ///
    /// # Panics
    ///
    /// As [`Self::pattern_tree_with`].
    pub(crate) fn pattern_tree(&self, pattern: Id<GNode>) -> PatternTree {
        self.pattern_tree_with(pattern, None)
    }

    /// `DCM2_pattern_tree::DCM2_pattern_tree(pattern, true, true, false, filter)` (0x800080) with `generate`
    /// (0x7ffef0). O(n + b) for the n nodes and b bonds of the trees.
    ///
    /// For each active bond of `pattern` (the first bonds of the full bond list +168, as many as its active count +16)
    /// with a d node of the type 42, the star d node must be a valid pattern (slot 304 `active_centre_component` and
    /// slot 303 `active_angle_component`), and the filter must take the gact of the star. Then the gact gets
    /// `add_tree` if it is not in a tree. If the filter also takes the goth, the goth then gets the same test.
    ///
    /// # Panics
    ///
    /// For a goth that the filter takes and that is not in a tree after the tree of its gact: no scenario gives it
    /// (task B.4).
    pub(crate) fn pattern_tree_with(&self, pattern: Id<GNode>, filter: Option<TreeFilter>) -> PatternTree {
        let mut tree = PatternTree {
            pattern,
            filter,
            nodes: Vec::new(),
            table: HashMap::new(),
            in_tree: HashSet::new(),
            pushed: HashSet::new(),
        };
        for h in self.active_bonds(pattern) {
            let d = self.bonds[h].d_node;
            if !self.valid_tree_pattern(d) {
                continue;
            }
            let star = self
                .pattern_star_of_d(d)
                .expect("a d node of the type 42 is a star d node of a pattern star");
            let gact = self.gact_node(star);
            if !tree.takes(self.geometry(gact).kind) {
                continue;
            }
            if !tree.in_tree.contains(&gact) {
                self.add_tree(&mut tree, gact);
            }
            let goth = self.goth_node(star);
            assert!(
                !tree.takes(self.geometry(goth).kind) || tree.in_tree.contains(&goth),
                "add_tree (0x7ff730) of the goth of a pattern star in DCM2_pattern_tree::generate (0x7ffef0) comes with \
                 task B.4"
            );
        }
        tree
    }

    /// `DCM2_pattern_tree::valid_pattern(d)` (0x7fe680) of a tree with the bytes +80 and +81 set and +82 clear: the
    /// type 42, slot 304 (`active_centre_component`), and slot 303 (`active_angle_component`). O(1).
    fn valid_tree_pattern(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind != PATTERN_STAR_D {
            return false;
        }
        let (angle, centre) = self.pattern_d_components(d);
        centre && angle
    }

    /// `DCM2_pattern_tree::add_tree(root)` (0x7ff730): the walk from `root` with three stacks. O(n + b) for the n
    /// nodes and b bonds of the tree.
    ///
    /// The stacks hold the nodes, the multipliers (0 for the root), and the signs (1 for the root). A popped node that
    /// is not in a tree gets a [`TreeNode`] and `push_identicals` (0x5ef0b0). Each popped node gets
    /// `collect_neighbours`, and each neighbour goes to the stacks with the multiplier plus its step and the sign times
    /// its step. Thus the walk takes the neighbours in the sequence of `collect_neighbours`.
    fn add_tree(&self, tree: &mut PatternTree, root: Id<GNode>) {
        tree.pushed.insert(root);
        let mut stack: Vec<Neighbour> = vec![(root, 0, Some(1))];
        while let Some((g, mult, sign)) = stack.pop() {
            if !tree.in_tree.contains(&g) {
                let node = TreeNode { g, root, mult, sign };
                tree.insert(node, self.g_nodes[g].identity_class);
                self.push_identicals(g, &mut tree.in_tree);
            }
            // The original pops the neighbours from a second stack and pushes them, thus the first neighbour is on top.
            let neighbours = self.tree_neighbours(tree, g);
            stack.extend(
                neighbours
                    .into_iter()
                    .rev()
                    .map(|(n, step, sign_step)| (n, mult.wrapping_add(step), sign_product(sign_step, sign))),
            );
        }
    }

    /// `DCM2_g_node::push_identicals(flagged)` (0x5ef0b0): put `g` into `set`, and through each identity bond (bit 0
    /// of d +296) of the active bonds of `g` (the first bonds of the full bond list +168, as many as its active count
    /// +16), each other node that is not in `set` in the same way. O(n + b) in the identicals.
    pub(crate) fn push_identicals(&self, g: Id<GNode>, set: &mut HashSet<Id<GNode>>) {
        if !set.insert(g) {
            return;
        }
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0 {
                self.push_identicals(self.other_node(h), set);
            }
        }
    }

    /// `DCM2_pattern_tree::collect_neighbours(g, nodes, mults, signs)` (0x7fe710) of a tree with no filter and the
    /// byte +82 clear: the neighbours of `g` in the sequence of the pushes. O(b) in the bonds of `g`.
    ///
    /// For each active bond of `g` (the first bonds of the full bond list +168, as many as its active count +16):
    ///
    /// - An identity bond (bit 0 of d +296): the other node, the step 0, and `parallel_alignment_sign(g, other)`.
    /// - A PARALLEL with slot 113 of `g` (`angle_only`): a named panic.
    /// - A valid pattern ([`Self::valid_tree_pattern`]) of the pattern node of the tree (`DCM2_h_node::pattern_node`):
    ///   the partner (`star_partner`), the step slot 293 (`pattern_multiplier(g, partner)`, the call at 0x7feaaa reads
    ///   the partner in rdx), and the sign −1 for the root 2 or 4 of the PATTERNED d node (+560 of the star), else 1.
    ///
    /// The filter of the tree must take a neighbour, and a neighbour must also be new in the set +56
    /// (`DCM2_flagged_nodes_base::push`).
    ///
    /// # Panics
    ///
    /// For a PARALLEL of a node with `angle_only`: no scenario gives it (task B.4).
    fn tree_neighbours(&self, tree: &mut PatternTree, g: Id<GNode>) -> Vec<Neighbour> {
        let mut out = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                let other = self.other_node(h);
                if tree.takes(self.geometry(other).kind) && tree.pushed.insert(other) {
                    out.push((other, 0, self.tree_alignment_sign(g)));
                }
                continue;
            }
            if self.d_nodes[d].kind == ConstraintKind::PARALLEL && self.angle_only(g) {
                panic!(
                    "the PARALLEL of an angle only node in DCM2_pattern_tree::collect_neighbours (0x7fe710) comes with task B.4"
                );
            }
            if !self.valid_tree_pattern(d) || self.bond_pattern_node(h) != Some(tree.pattern) {
                continue;
            }
            let star = self
                .pattern_star_of_d(d)
                .expect("a valid pattern is a star d node of a pattern star");
            let partner = self
                .star_partner_of(star, self.bonds[h].g_node)
                .expect("an end of a pattern star has a partner (slot 277)");
            if !tree.takes(self.geometry(partner).kind) || !tree.pushed.insert(partner) {
                continue;
            }
            let origin = self
                .pattern_star_origin(d)
                .expect("a pattern star has its PATTERNED d node");
            let step = self.signed_pattern_multiplier(origin, self.bonds[h].g_node, partner);
            let root = self.d_nodes[origin].data.root(1);
            let sign = if (root - 2) & !2 == 0 { -1 } else { 1 };
            out.push((partner, step, Some(sign)));
        }
        out
    }

    /// `DCM2_g_node::parallel_alignment_sign(other)` (0x3b9a30) of `g` in a pattern tree: 0 for a node that is not
    /// directed. `None` for a directed node: the function reads the type classes or the parallel alignment, which the
    /// port does not have here (task B.4). O(1).
    fn tree_alignment_sign(&self, g: Id<GNode>) -> Option<i32> {
        (!self.directed(g)).then_some(0)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::prune_guards::tests::{lines, points};
    use super::*;
    use crate::system::test_app::TestApp;

    /// Give the identity classes 1 to 4 to the nodes of the model of [`points`], as the positive classes of the
    /// scenarios.
    pub(in crate::system::patterns) fn with_classes(s: &mut System<TestApp>, g: &[Id<GNode>]) {
        for (class, &node) in (1..).zip(g) {
            s.g_nodes[node].identity_class = class;
        }
    }

    #[test]
    fn the_tree_of_a_pattern_star_has_its_two_ends_with_the_multiplier_of_the_star() {
        let (mut s, g, d) = points();
        with_classes(&mut s, &g);
        let tree = s.pattern_tree(g[3]);
        let m = s.signed_pattern_multiplier(d, g[1], g[2]);
        assert_ne!(m, 0, "the PATTERNED d node has the multiplier 2");
        let nodes: Vec<(Id<GNode>, Id<GNode>, i32)> = tree.nodes.iter().map(|n| (n.g, n.root, n.mult)).collect();
        assert_eq!(nodes, [(g[1], g[1], 0), (g[2], g[1], m)]);
        assert_eq!(tree.mult(2, 3), Some(m));
        assert_eq!(tree.mult(3, 2), Some(-m));
        assert_eq!(tree.mult(2, 2), Some(0), "one positive identity class");
        assert_eq!(tree.mult(1, 2), None, "the line is not in the tree");
        assert_eq!(tree.sign(2), Some(1), "the root has the sign 1");
        assert!(
            matches!(tree.sign(3), Some(1 | -1)),
            "the star gives the sign of its root"
        );
    }

    #[test]
    fn the_mult_from_a_tree_node_starts_at_that_node() {
        let (mut s, g, d) = points();
        with_classes(&mut s, &g);
        let tree = s.pattern_tree_with(g[3], Some(points_and_circles));
        let m = s.signed_pattern_multiplier(d, g[1], g[2]);
        assert_eq!(tree.mult_from(0, 2, 3), Some(m));
        assert_eq!(tree.mult_from(1, 3, 2), Some(-m));
        assert_eq!(tree.mult_from(0, 2, 2), Some(0), "one positive identity class");
        assert_eq!(tree.mult_from(0, 2, 1), None, "the line is not in the tree");
    }

    #[test]
    fn points_and_circles_takes_the_types_0_2_and_12() {
        let takes: Vec<i32> = (0..=21).filter(|&t| points_and_circles(GeometryKind(t))).collect();
        assert_eq!(takes, [0, 2, 12]);
    }

    #[test]
    fn find_gives_the_last_node_of_a_key() {
        let (s, g, _) = points();
        let tree = s.pattern_tree(g[3]);
        assert_eq!(s.g_nodes[g[1]].identity_class, s.g_nodes[g[2]].identity_class);
        let class = s.g_nodes[g[1]].identity_class;
        assert_eq!(tree.find(class).map(|n| n.g), Some(g[2]));
    }

    #[test]
    #[should_panic(expected = "the sign of a pattern tree node from parallel_alignment_sign (0x3b9a30)")]
    fn the_sign_of_a_line_from_an_identity_bond_is_not_ported() {
        let (mut s, g, _) = lines();
        with_classes(&mut s, &g);
        let mut tree = s.pattern_tree(g[3]);
        tree.nodes[1].sign = s.tree_alignment_sign(g[1]);
        let _ = tree.sign(3);
    }

    #[test]
    fn the_sign_product_with_the_sign_0_is_0() {
        assert_eq!(sign_product(Some(0), None), Some(0));
        assert_eq!(sign_product(None, Some(0)), Some(0));
        assert_eq!(sign_product(Some(-1), Some(-1)), Some(1));
        assert_eq!(sign_product(Some(1), None), None);
    }

    #[test]
    fn a_point_is_not_angle_only() {
        let (s, g, _) = points();
        assert!(!s.angle_only(g[1]));
    }
}
