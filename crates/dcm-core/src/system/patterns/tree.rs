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
use super::super::type_classes::GComp;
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
    /// The alignment sign from the root (+44). `None` where `parallel_alignment_sign` (0x3b9a30) reads an alignment
    /// table with a case that the port does not have: refer to [`System::parallel_alignment_sign`].
    sign: Option<i32>,
}

/// The filter of a pattern tree (+88): a function of the geometry type of a g node. A node that the filter rejects does
/// not go into the tree.
pub(crate) type TreeFilter = fn(GeometryKind) -> bool;

/// The filter of a tree: none, a function of the geometry type ([`TreeFilter`]), or
/// `supported_for_imply_angles_from_closed_circular` (0x7c5220), which reads more than the type.
#[derive(Clone, Copy, Debug)]
enum Filter {
    /// No filter (+88 is null)
    None,
    /// A filter of the geometry type
    Kind(TreeFilter),
    /// `supported_for_imply_angles_from_closed_circular` (0x7c5220): refer to [`System::supported_for_closed_angles`]
    ClosedCircularAngles,
}

/// `only_points(g)` (0x7c11a0 and 0x362c10): the geometry type 0. O(1).
pub(crate) fn only_points(kind: GeometryKind) -> bool {
    kind == GeometryKind::POINT
}

/// `only_circles(g)` (0x7c1150): the geometry types 2 and 12. O(1).
pub(crate) fn only_circles(kind: GeometryKind) -> bool {
    kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE
}

/// `points_and_lines(g)` (0x7c1170): the geometry types 0 and 1 (an unsigned compare with 1). O(1).
pub(crate) fn points_and_lines(kind: GeometryKind) -> bool {
    u32::try_from(kind.0).is_ok_and(|k| k <= 1)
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
    /// The filter (+88)
    filter: Filter,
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
        self.find_index(class).map(|i| &self.nodes[i])
    }

    /// The index in [`Self::nodes`] of the node of the key `class` ([`Self::find`]). O(1).
    fn find_index(&self, class: i32) -> Option<usize> {
        self.table.get(&class).and_then(|indices| indices.last()).copied()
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

    /// The number of nodes of the tree (+32). O(1).
    pub(crate) fn len(&self) -> usize {
        self.nodes.len()
    }

    /// The alignment sign (+44) of the node of the key `class`. O(1).
    ///
    /// `DCM2_pattern_diamonds` gives null for the last argument of each call of `mult`, thus it does not read the
    /// sign. `imply_angles_from_closed_circular` reads it with [`System::tree_mult_signed`]. The function is for the
    /// unit tests.
    ///
    /// # Panics
    ///
    /// For a sign that `parallel_alignment_sign` (0x3b9a30) cannot give (an alignment table with a case that the port
    /// does not have, task B.4).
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
    /// `true` if the filter of `tree` takes the g node `g`, or if the tree has no filter. O(1).
    fn tree_takes(&self, tree: &PatternTree, g: Id<GNode>) -> bool {
        match tree.filter {
            Filter::None => true,
            Filter::Kind(filter) => filter(self.geometry(g).kind),
            Filter::ClosedCircularAngles => self.supported_for_closed_angles(g),
        }
    }

    /// `supported_for_imply_angles_from_closed_circular(g)` (0x7c5220): `an_angular_geometry(true)` (0x5913e0,
    /// [`Self::an_angular_geometry_strict`]), not a regenerated parametric (`a_regenerated_parametric(false)`), and
    /// not a copy node (slot 304, `a_copy_g_node`). O(1).
    pub(crate) fn supported_for_closed_angles(&self, g: Id<GNode>) -> bool {
        self.an_angular_geometry_strict(g)
            && !self.a_regenerated_parametric(g, false)
            && self.g_nodes[g].copy_of.is_none()
    }

    /// `DCM2_pattern_tree::mult(it, jt, &m, &s)` (0x7fe430) with the two tree nodes `i` and `j` (indices into
    /// [`PatternTree::nodes`]): the multiplier m and the alignment sign s from the node of `i` to the node of `j`, or
    /// `None` if the result is `false`. O(1).
    ///
    /// Two g nodes in one positive identity class (+144) give m = 0 and s = `parallel_alignment_sign` of the two g
    /// nodes ([`Self::parallel_alignment_sign`]). Else the two tree nodes must have the same root: m is the multiplier
    /// of `j` minus the multiplier of `i`, and s is the product of their signs.
    ///
    /// # Panics
    ///
    /// For a sign that `parallel_alignment_sign` cannot give (an alignment table with a case that the port does not
    /// have, task B.4).
    pub(crate) fn tree_mult_signed(&self, tree: &PatternTree, i: usize, j: usize) -> Option<(i32, i32)> {
        let (a, b) = (&tree.nodes[i], &tree.nodes[j]);
        let class = self.g_nodes[a.g].identity_class;
        let sign = if class > 0 && self.g_nodes[b.g].identity_class == class {
            Some((0, self.parallel_alignment_sign(a.g, b.g)))
        } else if a.root == b.root {
            Some((b.mult.wrapping_sub(a.mult), sign_product(b.sign, a.sign)))
        } else {
            None
        };
        sign.map(|(m, s)| {
            let s = s.unwrap_or_else(|| {
                panic!(
                    "the sign of DCM2_pattern_tree::mult (0x7fe430) from parallel_alignment_sign (0x3b9a30) of a \
                     direction alignment table with a case that the port does not have comes with task B.4"
                )
            });
            (m, s)
        })
    }

    /// `DCM2_pattern_tree::patterned_to(g, m, s, half)` (0x7fe530) of `tree`: the node at the multiplier `m` from `g`
    /// in the tree of `g`, or `None`. O(t) for the t nodes of the tree of `g`.
    ///
    /// A is the node of the key of `g` (the identity class +144), and the walk starts at the node of the key of the
    /// root of A, along the list (+8) while the root is the root of A. For each node N, k is the multiplier of N minus
    /// the multiplier of A. Slot 367 of the pattern (`equal_multipliers(m, k, half)`, [`Self::equal_multipliers_half`];
    /// the base `DCM2_pattern_node::equal_multipliers` is `m == k`) must be `true`. Then N is the result if the
    /// product of the signs of N and A is `s`, or if `s` is 0.
    ///
    /// # Panics
    ///
    /// For `s` not 0 and a sign that `parallel_alignment_sign` (0x3b9a30) cannot give (task B.4).
    pub(crate) fn tree_patterned_to(
        &self,
        tree: &PatternTree,
        g: Id<GNode>,
        m: i32,
        s: i32,
        half: bool,
    ) -> Option<Id<GNode>> {
        let a = tree.nodes[tree.find_index(self.g_nodes[g].identity_class)?];
        let start = tree.find_index(self.g_nodes[a.root].identity_class)?;
        for node in &tree.nodes[start..] {
            if node.root != a.root {
                return None;
            }
            if !self.equal_multipliers_half(tree.pattern, m, node.mult.wrapping_sub(a.mult), half) {
                continue;
            }
            if s == 0 {
                return Some(node.g);
            }
            let product = sign_product(node.sign, a.sign).unwrap_or_else(|| {
                panic!(
                    "the sign of DCM2_pattern_tree::patterned_to (0x7fe530) from parallel_alignment_sign (0x3b9a30) \
                     comes with task B.4"
                )
            });
            if product == s {
                return Some(node.g);
            }
        }
        None
    }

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
    /// As [`Self::add_tree`].
    pub(crate) fn pattern_tree_with(&self, pattern: Id<GNode>, filter: Option<TreeFilter>) -> PatternTree {
        self.generate_tree(pattern, filter.map_or(Filter::None, Filter::Kind))
    }

    /// `DCM2_pattern_tree(pattern, true, true, false, supported_for_imply_angles_from_closed_circular)` (0x800080), as
    /// `imply_angles_from_closed_circular` (0x7d6e40) makes it: the trees of the angular geometries of the pattern
    /// stars ([`Self::supported_for_closed_angles`]). O(n + b) for the n nodes and b bonds of the trees.
    ///
    /// # Panics
    ///
    /// As [`Self::add_tree`].
    pub(crate) fn closed_circular_angle_tree(&self, pattern: Id<GNode>) -> PatternTree {
        self.generate_tree(pattern, Filter::ClosedCircularAngles)
    }

    /// The constructor (0x800080) and `generate` (0x7ffef0) of a tree with the filter `filter`: refer to
    /// [`Self::pattern_tree_with`]. O(n + b).
    fn generate_tree(&self, pattern: Id<GNode>, filter: Filter) -> PatternTree {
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
            if !self.tree_takes(&tree, gact) {
                continue;
            }
            if !tree.in_tree.contains(&gact) {
                self.add_tree(&mut tree, gact);
            }
            let goth = self.goth_node(star);
            if self.tree_takes(&tree, goth) && !tree.in_tree.contains(&goth) {
                self.add_tree(&mut tree, goth);
            }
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
    ///
    /// # Panics
    ///
    /// For a tree of 23 nodes or more ([`PatternTree::insert`]).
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
    /// - An identity bond (bit 0 of d +296), or a PARALLEL with slot 113 of `g` (`angle_only`): the other node, the
    ///   step 0, and `parallel_alignment_sign(g, other)` ([`Self::parallel_alignment_sign`]). The byte +82 is clear,
    ///   thus slot 107 of the d node is not read.
    /// - A valid pattern ([`Self::valid_tree_pattern`]) of the pattern node of the tree (`DCM2_h_node::pattern_node`):
    ///   the partner (`star_partner`), the step slot 293 (`pattern_multiplier(g, partner)`, the call at 0x7feaaa reads
    ///   the partner in rdx), and the sign −1 for the root 2 or 4 of the PATTERNED d node (+560 of the star), else 1.
    ///
    /// The filter of the tree must take a neighbour, and a neighbour must also be new in the set +56
    /// (`DCM2_flagged_nodes_base::push`).
    fn tree_neighbours(&self, tree: &mut PatternTree, g: Id<GNode>) -> Vec<Neighbour> {
        let mut out = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0
                || (self.d_nodes[d].kind == ConstraintKind::PARALLEL && self.angle_only(g))
            {
                let other = self.other_node(h);
                if self.tree_takes(tree, other) && tree.pushed.insert(other) {
                    out.push((other, 0, self.parallel_alignment_sign(g, other)));
                }
                continue;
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
            if !self.tree_takes(tree, partner) || !tree.pushed.insert(partner) {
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

    /// `DCM2_g_node::parallel_alignment_sign(other)` (0x3b9a30) of `g`: 1 for two aligned nodes, −1 for two
    /// anti-aligned nodes, else 0. O(1).
    ///
    /// 1. A node that is not directed (`DCM2_g_node::directed`) gives 0.
    /// 2. With a type class of `g` (`DCM2_g_node::type_class()`, 0xb39120): `relative_alignment(other)` (0x3b9700)
    ///    gives 1 for ALIGN (2), −1 for ANTI_ALIGN (3), else 0.
    /// 3. Else with a pp alignment class of `g` (+164): `DCM2_g_node_util::parallel_alignment(g, other)` (0x85b450,
    ///    [`parallel_alignment`]). Else 0.
    ///
    /// The result is `None` if `relative_alignment` reads an alignment table with a case that the port does not have.
    pub(crate) fn parallel_alignment_sign(&self, g: Id<GNode>, other: Id<GNode>) -> Option<i32> {
        if !self.directed(g) {
            return Some(0);
        }
        if self.node_class(g, GComp::of_kind(self.geometry(g).kind)).is_none() {
            let (a, b) = (self.g_nodes[g].pp_class, self.g_nodes[other].pp_class);
            return Some(if a != 0 { parallel_alignment(a, b) } else { 0 });
        }
        let p = self.partition_of(g);
        let alignment = self.relative_alignment(p, self.active_tt(p), g, other).ok()?;
        Some(match alignment {
            2 => 1,
            3 => -1,
            _ => 0,
        })
    }
}

/// `DCM2_g_node_util::parallel_alignment(a, b)` (0x85b450) with the pp alignment classes (+164) `a` and `b`: 0 if
/// the two classes (the bits from 2 up) differ or are 0. Else the difference d of the rotations (the bits 0 and 1, b
/// minus a, plus 4 if negative) gives 1 for 0, −1 for 2, and 0 for the other values. O(1).
fn parallel_alignment(a: i32, b: i32) -> i32 {
    if b & !3 != a & !3 || a & !3 == 0 {
        return 0;
    }
    let mut d = (b & 3) - (a & 3);
    if d < 0 {
        d += 4;
    } else if d == 0 {
        return 1;
    }
    -i32::from(d == 2)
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
    fn patterned_to_walks_the_tree_of_the_node_from_its_root() {
        let (mut s, g, d) = points();
        with_classes(&mut s, &g);
        let tree = s.pattern_tree(g[3]);
        let m = s.signed_pattern_multiplier(d, g[1], g[2]);
        assert_eq!(s.tree_patterned_to(&tree, g[1], m, 0, false), Some(g[2]));
        assert_eq!(s.tree_patterned_to(&tree, g[1], 0, 0, false), Some(g[1]));
        assert_eq!(s.tree_patterned_to(&tree, g[2], m.wrapping_neg(), 0, false), Some(g[1]));
        assert_eq!(s.tree_patterned_to(&tree, g[1], m.wrapping_add(1), 0, false), None);
        assert_eq!(
            s.tree_patterned_to(&tree, g[0], m, 0, false),
            None,
            "the line is not in the tree"
        );
        let sign = tree.sign(3).expect("the second point is in the tree");
        assert_eq!(s.tree_patterned_to(&tree, g[1], m, sign, false), Some(g[2]));
        assert_eq!(s.tree_patterned_to(&tree, g[1], m, sign.wrapping_neg(), false), None);
    }

    #[test]
    fn imply_pattern_misc_makes_nothing_for_a_linear_pattern_of_two_points() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        let main = s.main;
        let before = s.d_nodes.iter().count();
        assert!(!s.imply_pattern_misc(main));
        assert_eq!(s.d_nodes.iter().count(), before);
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
    fn the_alignment_sign_of_two_lines_with_no_type_class_reads_the_pp_classes() {
        let (mut s, g, _) = lines();
        assert_eq!(s.parallel_alignment_sign(g[1], g[2]), Some(0), "no pp class");
        s.g_nodes[g[1]].pp_class = 8;
        s.g_nodes[g[2]].pp_class = 8;
        assert_eq!(s.parallel_alignment_sign(g[1], g[2]), Some(1), "the same rotation");
        s.g_nodes[g[2]].pp_class = 10;
        assert_eq!(s.parallel_alignment_sign(g[1], g[2]), Some(-1), "the opposite rotation");
        s.g_nodes[g[2]].pp_class = 9;
        assert_eq!(
            s.parallel_alignment_sign(g[1], g[2]),
            Some(0),
            "a perpendicular rotation"
        );
        s.g_nodes[g[2]].pp_class = 12;
        assert_eq!(s.parallel_alignment_sign(g[1], g[2]), Some(0), "a different class");
        assert_eq!(
            s.parallel_alignment_sign(g[0], g[2]),
            Some(0),
            "a point is not directed"
        );
    }

    #[test]
    fn parallel_alignment_gives_minus_one_only_for_the_opposite_rotation() {
        assert_eq!(parallel_alignment(4, 4), 1);
        assert_eq!(parallel_alignment(5, 7), -1);
        assert_eq!(parallel_alignment(7, 5), -1);
        assert_eq!(parallel_alignment(7, 4), 0);
        assert_eq!(parallel_alignment(0, 0), 0, "the class 0");
    }

    #[test]
    fn the_closed_circular_angle_tree_takes_the_lines_of_a_star() {
        // The line g1 and the line g2 are the two ends of one star, thus they are in one tree.
        let (mut s, g, d) = lines();
        with_classes(&mut s, &g);
        let tree = s.closed_circular_angle_tree(g[3]);
        let m = s.signed_pattern_multiplier(d, g[1], g[2]);
        let nodes: Vec<(Id<GNode>, i32)> = tree.nodes.iter().map(|n| (n.g, n.mult)).collect();
        assert_eq!(nodes, [(g[1], 0), (g[2], m)]);
        assert_eq!(s.tree_mult_signed(&tree, 0, 1).map(|(m, _)| m), Some(m));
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
