//! The equal radius classes of `partition_geometry` (0x493ac0): `partition_equal_radii` (0x48fe00) of a circle with
//! its internal function (0x48f6e0), `partition_equal_ell_rad` (0x48e920) of an ellipse, and the two floods
//! `equal_radius_unbreakable_class` (0x48e120) and `equal_ell_rad_unbreakable_class` (0x48e410).
//!
//! The class of a circle and of the major radius of an ellipse is the field +156 ([`GNode::classes`] 2), and the class
//! of the minor radius of an ellipse is +160 ([`GNode::classes`] 3). A node of a set (the member list of a set g node)
//! walks the list of its set from the set: the set node and the other nodes of the partition list after it, and the
//! members of each set node of that list. A node in a rigid set (`in_rigid_set`, 0x5f3d20: the set of the type 10)
//! acts as a fixed node.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use super::type_classes::FcState;
use crate::model::arena::Id;
use crate::model::status::NodeStatus;

/// Bit 0 of the flag word +296 of a d node: an identity
const D_IDENTITY: u32 = 1;
/// Bit 1 of the flag word +296 of a d node: a d node between two fixed nodes
const D_BETWEEN_FIXED: u32 = 2;
/// The constraint type EQUAL_RADIUS
const EQUAL_RADIUS: i32 = 12;
/// The constraint type EQUAL_MAJOR_RADIUS
const EQUAL_MAJOR_RADIUS: i32 = 44;
/// The type bits of a set geometry (0x4000380)
const SET_BITS: u32 = 0x400_0380;
/// The dimension type RADIUS of `DCM2_g_node::internal_freedom` (0x6608c0)
const RADIUS: i32 = 3;
/// The geometry type of a set of the type 10 (a rigid set)
const RIGID_SET: i32 = 10;

/// The radius of a flood: the radius of a circle (the class +156), or the major (+156) or the minor (+160) radius of
/// an ellipse.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Radius {
    /// The radius of a circle (the types 2 and 12): `DCM2_equal_radii` (0x5c0600)
    Circle,
    /// The major radius of an ellipse: `DCM2_equal_major_radii` (0x5c0750)
    Major,
    /// The minor radius of an ellipse: `DCM2_equal_minor_radii` (0x5c07b0)
    Minor,
}

impl Radius {
    /// The radius of the constraint type `kind` (44 or 45) of `partition_equal_ell_rad`. O(1).
    const fn of_ellipse(kind: i32) -> Self {
        if kind == EQUAL_MAJOR_RADIUS {
            Self::Major
        } else {
            Self::Minor
        }
    }

    /// The index of the class in [`GNode::classes`]: 2 (+156) or 3 (+160). O(1).
    const fn slot(self) -> usize {
        match self {
            Self::Circle | Self::Major => 2,
            Self::Minor => 3,
        }
    }
}

/// The radius state of `partition_equal_radii` (0x48fe00): the arguments a4, a5, and a6 of the internal function.
#[derive(Debug)]
struct RadiiState {
    /// The radius of the first fixed node (a4)
    value: f64,
    /// The state (a5): 0, then 3 with the first radius, then 5 for a different radius
    state: FcState,
    /// The stack of the pairs (the EQUAL_RADIUS d node, then the identity d node) between two rigid sets (a6)
    stack: Vec<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::in_rigid_set()` (0x5f3d20): the list of `g` has a set (slots 10 and 7 of the list), and the set
    /// has the type 10. O(1).
    #[must_use]
    pub fn in_rigid_set(&self, g: Id<GNode>) -> bool {
        self.my_set(g).is_some_and(|set| self.geometry(set).kind.0 == RIGID_SET)
    }

    /// `true` if the node is fixed (+140 is 0). O(1).
    fn fixed_140(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].fixed.0 == 0
    }

    /// The next node (+16) of the list of `g`. O(1).
    fn next_in_list(&self, g: Id<GNode>) -> Id<GNode> {
        self.g_nodes[g].links.next().expect("a node of a list has a next node")
    }

    /// The nodes of the walk of the list of `g` in the three functions: from the set of the list (slot 7 of the list
    /// +8) round to the node before it, or from the next node of `g` round to the node before `g`. The do-while of the
    /// original reads its first node before the test, thus the walk of a list with only `g` reads `g`. O(n).
    fn list_walk(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let (start, mut v) = match self.my_set(g) {
            Some(set) => (set, set),
            None => (g, self.next_in_list(g)),
        };
        let mut nodes = Vec::new();
        loop {
            nodes.push(v);
            v = self.next_in_list(v);
            if v == start {
                return nodes;
            }
        }
    }

    /// `true` if the node has a set type (0x4000380 of the type bits): the walks read its member list (slot 26). O(1).
    fn set_node(&self, g: Id<GNode>) -> bool {
        self.geometry(g).type_bit & SET_BITS != 0
    }

    /// The other nodes of the list of the set of `g`, from the next node round to the node before `g`. O(n).
    fn set_siblings(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut nodes = Vec::new();
        let mut v = self.next_in_list(g);
        while v != g {
            nodes.push(v);
            v = self.next_in_list(v);
        }
        nodes
    }

    /// The type test and the compare of a flood: a circle (2 or 12) for [`Radius::Circle`], an ellipse (3) for the
    /// two ellipse radii, and the compare of `DCM2_equal_radii` (0x5c0600), `DCM2_equal_major_radii` (0x5c0750), or
    /// `DCM2_equal_minor_radii` (0x5c07b0) with the linear resolution. O(1).
    fn radius_candidate(&self, g: Id<GNode>, v: Id<GNode>, radius: Radius) -> bool {
        let kind = self.geometry(v).kind.0;
        let shape = match radius {
            Radius::Circle => kind == 2 || kind == 12,
            Radius::Major | Radius::Minor => kind == 3,
        };
        shape && self.equal_radius_values(g, v, radius)
    }

    /// `DCM2_equal_radii(g, v, L)` (0x5c0600), `DCM2_equal_major_radii` (0x5c0750), or `DCM2_equal_minor_radii`
    /// (0x5c07b0) with the linear resolution L: `L > |r(g) − r(v)|` of the radii in the state of the transforms
    /// (slots 54, 57, and 58 with `true`). A NaN gives `false`. `DCM2_equal_radii` of an ellipse `g` compares the two
    /// radii, and of a geometry that is not a circle or an ellipse gives `false`. O(1).
    fn equal_radius_values(&self, g: Id<GNode>, v: Id<GNode>, radius: Radius) -> bool {
        let linear = self.globals.resolutions.linear;
        let major = |x: Id<GNode>| self.ellipse_major_radius(x, true);
        let minor = |x: Id<GNode>| self.ellipse_minor_radius(x, true);
        match (radius, self.geometry(g).kind.0) {
            (Radius::Major, 3) => linear > (major(g) - major(v)).abs(),
            (Radius::Minor, 3) => linear > (minor(g) - minor(v)).abs(),
            (Radius::Circle, 3) => linear > (major(g) - major(v)).abs() && linear > (minor(g) - minor(v)).abs(),
            (Radius::Circle, 2 | 12) => linear > (self.circle_radius(g, true) - self.circle_radius(v, true)).abs(),
            _ => false,
        }
    }

    /// The candidate test of the list walk of a flood: the node has no class, it is fixed or in a rigid set, and it
    /// has the shape and the radius of `g` ([`Self::radius_candidate`]). O(1).
    fn flood_candidate(&self, g: Id<GNode>, v: Id<GNode>, radius: Radius) -> bool {
        self.g_nodes[v].classes[radius.slot()] == 0
            && (self.fixed_140(v) || self.in_rigid_set(v))
            && self.radius_candidate(g, v, radius)
    }

    /// `DCM2_g_node::equal_radius_unbreakable_class(c)` (0x48e120) and `equal_ell_rad_unbreakable_class(kind, c)`
    /// (0x48e410): a flood of the class `c`. O(n + b), plus the recursion.
    ///
    /// 1. The class of `g` becomes c. A class that is c already stops the function.
    /// 2. A fixed node or a node in a rigid set walks its list ([`Self::list_walk`]). A set node of the walk gives
    ///    each member that is a candidate ([`Self::flood_candidate`]) the flood. Each other node that is a candidate
    ///    gets the flood.
    /// 3. A node in a set that is not a rigid set walks the other members of its set: a member with an active bond
    ///    (the count +16 of the bond list), no class, the shape, and the radius of `g` gets the flood.
    /// 4. Each active identity (bit 0 of +296), from the head of the bond list, gives the flood to its other node.
    fn unbreakable_class(&mut self, g: Id<GNode>, radius: Radius, c: i32) {
        let slot = radius.slot();
        if self.g_nodes[g].classes[slot] == c {
            return;
        }
        self.g_nodes[g].classes[slot] = c;
        if self.fixed_140(g) || self.in_rigid_set(g) {
            for v in self.list_walk(g) {
                if self.set_node(v) {
                    for m in self.set_members(v) {
                        if self.flood_candidate(g, m, radius) {
                            self.unbreakable_class(m, radius, c);
                        }
                    }
                } else if self.flood_candidate(g, v, radius) {
                    self.unbreakable_class(v, radius, c);
                }
            }
        }
        if self.my_set(g).is_some() && !self.in_rigid_set(g) {
            for i in self.set_siblings(g) {
                if self.g_nodes[i].bond_counts.0[0] != 0
                    && self.g_nodes[i].classes[slot] == 0
                    && self.radius_candidate(g, i, radius)
                {
                    self.unbreakable_class(i, radius, c);
                }
            }
        }
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0 {
                let other = self.other_node(h);
                self.unbreakable_class(other, radius, c);
            }
        }
    }

    /// `DCM2_g_node::equal_radius_unbreakable_class(c)` (0x48e120) of a circle. Refer to
    /// [`Self::unbreakable_class`]. O(n + b), plus the recursion.
    pub(super) fn equal_radius_unbreakable_class(&mut self, g: Id<GNode>, c: i32) {
        self.unbreakable_class(g, Radius::Circle, c);
    }

    /// The walk of the second pass of the two partition functions (the label 8 of 0x48e920, and the decompiled lines
    /// 107 thru 133 of 0x48f6e0): each node of the list walk with the class `mark` gets `visit`. A set node of the walk
    /// gives `visit` to each member with the mark. `gate` selects the nodes of the walk that act. O(n), plus `visit`.
    fn walk_marked(
        &mut self,
        g: Id<GNode>,
        slot: usize,
        mark: i32,
        gate: impl Fn(&Self, Id<GNode>) -> bool,
        mut visit: impl FnMut(&mut Self, Id<GNode>),
    ) {
        for v in self.list_walk(g) {
            if !gate(self, v) {
                continue;
            }
            if self.set_node(v) {
                for m in self.set_members(v) {
                    if self.g_nodes[m].classes[slot] == mark {
                        visit(self, m);
                    }
                }
            } else if self.g_nodes[v].classes[slot] == mark {
                visit(self, v);
            }
        }
    }

    /// `DCM2_g_node::partition_equal_ell_rad(kind, a3, a4, from)` (0x48e920) for EQUAL_MAJOR_RADIUS (44, the class
    /// +156) and EQUAL_MINOR_RADIUS (45, the class +160) of an ellipse. The result is 1 for a new class or a node with
    /// the mark, else 0. O(b) for b bonds, plus the recursion.
    ///
    /// The mark is a3 + 1 for a positive class, else a3 − 1.
    ///
    /// 1. The first pass (`a4`): a class that is not 0 gives 0. Else the class becomes a3.
    /// 2. The second pass: a class that is not 0 and not the mark gives 0. A class 0 gets
    ///    `equal_ell_rad_unbreakable_class(mark)` first. The class becomes a3. A fixed node or a node in a rigid set
    ///    runs the function on each node of its list walk with the mark ([`Self::walk_marked`]). Then a node in a set
    ///    that is not a rigid set runs it on each other member of its set with the mark.
    /// 3. The loop over the active bonds from the head (the count +16 read again after each recursion and each
    ///    prune), without the bond of `from`, for the d nodes with the bit 2 of +296 equal to `a4`:
    ///    - A d node of the type `kind` to a node with a class that is not a3 and not the mark recurses into that
    ///      node. If the two nodes are in sets and have equal radii, the d node is redundant first (`make_passive`
    ///      in the first pass, else slot 58, `prune(14)`).
    ///    - A d node of the type `kind` to a node with a3 or the mark is redundant if the internal freedom of the
    ///      radius is not contradicted. For two fixed nodes, slot 29 (`set_status(2)`) of the d node follows.
    ///    - An identity recurses into its other node.
    pub(super) fn partition_equal_ell_rad(
        &mut self,
        g: Id<GNode>,
        kind: i32,
        a3: i32,
        a4: bool,
        from: Option<Id<DNode>>,
    ) -> i32 {
        let radius = Radius::of_ellipse(kind);
        let slot = radius.slot();
        let mark = if a3 > 0 { a3 + 1 } else { a3 - 1 };
        let old = self.g_nodes[g].classes[slot];
        if a4 {
            if old != 0 {
                return 0;
            }
            self.g_nodes[g].classes[slot] = a3;
        } else {
            if old != 0 && old != mark {
                return 0;
            }
            if old == 0 {
                self.unbreakable_class(g, radius, mark);
            }
            self.g_nodes[g].classes[slot] = a3;
            if self.fixed_140(g) || self.in_rigid_set(g) {
                self.walk_marked(
                    g,
                    slot,
                    mark,
                    |_, _| true,
                    |s, v| {
                        s.partition_equal_ell_rad(v, kind, a3, false, None);
                    },
                );
            }
            if self.my_set(g).is_some() && !self.in_rigid_set(g) {
                for i in self.set_siblings(g) {
                    if self.g_nodes[i].classes[slot] == mark {
                        self.partition_equal_ell_rad(i, kind, a3, false, None);
                    }
                }
            }
        }
        let tt = self.active_tt(self.partition_of(g));
        let contradicted = self
            .internal_freedom_of(g, kind, tt)
            .is_some_and(|f| self.type_classes.freedoms[f].value.state == FcState::Contradicted);
        let list = self.g_nodes[g].bonds;
        let mut active = self.g_nodes[g].bond_counts.0[0];
        if active <= 0 {
            return 1;
        }
        let mut visited = 0;
        let mut cursor = self.bond_lists[list].head();
        while let Some(mut h) = cursor {
            let d = self.bonds[h].d_node;
            let flags = self.d_nodes[d].flags;
            if Some(d) == from || a4 != (flags & D_BETWEEN_FIXED != 0) {
                visited += 1;
            } else if self.d_nodes[d].kind.0 == kind {
                let other = self.other_node(h);
                let class = self.g_nodes[other].classes[slot];
                if class != a3 && class != mark {
                    let in_sets = self.my_set(g).is_some()
                        && self.my_set(other).is_some()
                        && self.equal_radius_values(g, other, radius);
                    if in_sets {
                        h = self.redundant_radius(d, h, a4, &mut visited);
                    } else {
                        visited += 1;
                    }
                    self.partition_equal_ell_rad(other, kind, a3, a4, Some(d));
                    active = self.g_nodes[g].bond_counts.0[0];
                } else if contradicted {
                    visited += 1;
                } else {
                    h = self.redundant_radius(d, h, a4, &mut visited);
                    if self.fixed_140(g) && self.fixed_140(other) {
                        self.set_d_status(d, 2);
                    }
                    active = self.g_nodes[g].bond_counts.0[0];
                }
            } else {
                visited += 1;
                if flags & D_IDENTITY != 0 {
                    let other = self.other_node(h);
                    self.partition_equal_ell_rad(other, kind, a3, a4, Some(d));
                    active = self.g_nodes[g].bond_counts.0[0];
                }
            }
            cursor = (visited < active).then(|| self.next_bond(h));
        }
        1
    }

    /// A redundant radius d node of the loop of a partition function (the labels 75 of 0x48f6e0 and of 0x48e920):
    /// `make_passive` in the first pass (`a2`), else slot 58 (`prune(14)`) adds 1 to `visited` if it gives `false`.
    /// The result is the bond before the next bond of `h`, from which the loop continues. O(1), plus the prune.
    fn redundant_radius(
        &mut self,
        d: Id<DNode>,
        h: Id<super::nodes::Bond>,
        a2: bool,
        visited: &mut i32,
    ) -> Id<super::nodes::Bond> {
        let next = self.next_bond(h);
        if a2 {
            self.make_passive(d);
        } else {
            *visited += i32::from(!self.prune_d_node(d, NodeStatus::Pruned));
        }
        self.bonds[next]
            .links
            .prev()
            .expect("a bond of a circular list has a previous bond")
    }

    /// `DCM2_g_node::partition_equal_radii(a1, a2)` (0x48fe00): the equal radius class (+156) of a circle. The
    /// result is 1 for a new class or a node with the mark, else 0. O(n + b), plus the recursion.
    ///
    /// The function runs the internal function (0x48f6e0, [`Self::partition_equal_radii_internal`]) with the radius
    /// state 0 and an empty stack. If the result is `true` and the state is 3 (the fixed nodes of the class have one
    /// radius), each pair of the stack from the top (the identity d node, then the EQUAL_RADIUS d node) whose four
    /// bonds are active gets slot 58 (`prune(14)`) of the EQUAL_RADIUS d node. With `collect_constraint_loops(0)`,
    /// the loop "partition_equal_radii" of the two d nodes follows.
    pub(super) fn partition_equal_radii(&mut self, g: Id<GNode>, a1: i32, a2: bool) -> i32 {
        let mut state = RadiiState {
            value: 0.0,
            state: FcState::Free,
            stack: Vec::new(),
        };
        let result = self.partition_equal_radii_internal(g, a1, a2, None, &mut state);
        if result && state.state == FcState::Fixed {
            let active = |s: &Self, d: Id<DNode>| s.d_nodes[d].bonds.iter().all(|&b| !s.bonds[b].passive);
            while let (Some(identity), Some(equal)) = (state.stack.pop(), state.stack.pop()) {
                if active(self, identity) && active(self, equal) {
                    self.prune_d_node(equal, NodeStatus::Pruned);
                    let p = self.partition_of_d(identity);
                    if self.collect_constraint_loops(p, 0) {
                        self.partitions[p].plan.zero_triangle_loops.push(vec![identity, equal]);
                    }
                }
            }
        }
        i32::from(result)
    }

    /// `DCM2_g_node::partition_equal_radii_internal(a1, a2, from, a4, a5, a6)` (0x48f6e0). O(n + b) for n nodes and
    /// b bonds, plus the recursion.
    ///
    /// The mark is a1 + 1 for a positive class, else a1 − 1. The recursion budget (+2672, 124 for each level) is not
    /// ported: the models stay far below its 3225 levels.
    ///
    /// 1. The first pass (`a2`): a class that is not 0 gives `false`. Else the class becomes a1.
    /// 2. The second pass: a class that is not 0 and not the mark gives `false`. A class 0 gets
    ///    [`Self::equal_radius_unbreakable_class`] with the mark first. The class becomes a1. A fixed node or a node
    ///    in a set walks its list ([`Self::walk_marked`]): a fixed node, a node in a rigid set, or the set of the node
    ///    runs the function on the nodes with the mark. Then the radius (slot 54, `true`) goes into the state: the
    ///    state 0 becomes 3 with the radius, the state 3 becomes 5 for a radius that differs by more than the linear
    ///    resolution (or a NaN), and the state 2 becomes 5.
    /// 3. The loop over the active bonds from the head (the count +16 read again after each recursion and each
    ///    prune), without the bond of `from`, for the d nodes with the bit 2 of +296 equal to `a2`. Refer to
    ///    [`Self::equal_radius_bond`] for an EQUAL_RADIUS. An identity recurses into its other node with the identity
    ///    as `from`. In the state 3, if the end of the identity outside the identity class of the node (+144) and the
    ///    other node are in rigid sets, `from` is an EQUAL_RADIUS, and the end has the radius of the node, the pair
    ///    (`from`, the identity) goes onto the stack first.
    ///
    /// Measured with `gdb` at 0x48fcde in the CAD model of the seed 4076: four prunes of the second pass.
    fn partition_equal_radii_internal(
        &mut self,
        g: Id<GNode>,
        a1: i32,
        a2: bool,
        from: Option<Id<DNode>>,
        st: &mut RadiiState,
    ) -> bool {
        let mark = if a1 > 0 { a1 + 1 } else { a1 - 1 };
        let class = self.g_nodes[g].classes[2];
        if a2 {
            if class != 0 {
                return false;
            }
            self.g_nodes[g].classes[2] = a1;
        } else {
            if class != 0 && class != mark {
                return false;
            }
            if class == 0 {
                self.equal_radius_unbreakable_class(g, mark);
            }
            self.g_nodes[g].classes[2] = a1;
            let set = self.my_set(g);
            if self.fixed_140(g) || set.is_some() {
                let walk_all = self.fixed_140(g) || self.in_rigid_set(g);
                self.walk_marked(
                    g,
                    2,
                    mark,
                    |_, v| walk_all || Some(v) == set,
                    |s, v| {
                        s.partition_equal_radii_internal(v, a1, false, None, st);
                    },
                );
                let r = self.circle_radius(g, true);
                match st.state {
                    FcState::Defined => st.state = FcState::Contradicted,
                    FcState::Fixed => {
                        // `fabs(a4 − r) <= L`: a NaN gives the state 5.
                        let within = (st.value - r).abs() <= self.globals.resolutions.linear;
                        if !within {
                            st.state = FcState::Contradicted;
                        }
                    }
                    FcState::Free => {
                        st.state = FcState::Fixed;
                        st.value = r;
                    }
                    _ => {}
                }
            }
        }
        let tt = self.active_tt(self.partition_of(g));
        let contradicted = self
            .internal_freedom_of(g, RADIUS, tt)
            .is_some_and(|f| self.type_classes.freedoms[f].value.state == FcState::Contradicted);
        let list = self.g_nodes[g].bonds;
        let mut active = self.g_nodes[g].bond_counts.0[0];
        let mut visited = 0;
        let mut cursor = self.bond_lists[list].head();
        while let Some(h) = cursor.filter(|_| active > 0) {
            let d = self.bonds[h].d_node;
            let flags = self.d_nodes[d].flags;
            let mut h = h;
            if Some(d) == from || (flags & D_BETWEEN_FIXED != 0) != a2 {
                visited += 1;
            } else if self.d_nodes[d].kind.0 == EQUAL_RADIUS {
                h = self.equal_radius_bond(g, h, a1, a2, contradicted, &mut visited, st);
                active = self.g_nodes[g].bond_counts.0[0];
            } else if flags & D_IDENTITY != 0 {
                let other = self.other_node(h);
                if st.state == FcState::Fixed {
                    self.push_rigid_pair(g, d, other, from, st);
                }
                self.partition_equal_radii_internal(other, a1, a2, Some(d), st);
                visited += 1;
                active = self.g_nodes[g].bond_counts.0[0];
            } else {
                visited += 1;
            }
            cursor = (visited < active).then(|| self.next_bond(h));
        }
        true
    }

    /// The push of the decompiled lines 160 thru 176 of 0x48f6e0 for the identity `d` from `g` to `other`. O(1).
    ///
    /// The end of `d` is the g node of its first bond, or of its second bond if the first one has the identity class
    /// (+144, more than 0) of `g`. If that end and `other` are in rigid sets, `from` is an EQUAL_RADIUS, and the end has
    /// the radius of `g` (`DCM2_equal_radii`), `from` and then `d` go onto the stack.
    fn push_rigid_pair(
        &self,
        g: Id<GNode>,
        d: Id<DNode>,
        other: Id<GNode>,
        from: Option<Id<DNode>>,
        st: &mut RadiiState,
    ) {
        let [b0, b1] = self.d_nodes[d].bonds;
        let mut end = self.bonds[b0].g_node;
        let class = self.g_nodes[end].identity_class;
        if class > 0 && class == self.g_nodes[g].identity_class {
            end = self.bonds[b1].g_node;
        }
        if !self.in_rigid_set(end) || !self.in_rigid_set(other) {
            return;
        }
        if let Some(f) = from
            && self.d_nodes[f].kind.0 == EQUAL_RADIUS
            && self.equal_radius_values(g, end, Radius::Circle)
        {
            st.stack.push(f);
            st.stack.push(d);
        }
    }

    /// An EQUAL_RADIUS bond `h` of the loop of [`Self::partition_equal_radii_internal`] (the decompiled lines 218
    /// thru 300). The result is the bond from which the loop continues. O(1), plus the recursion and the prune.
    ///
    /// With c the class of the other node and "same" for c equal to a1 or the mark:
    ///
    /// - The two nodes in rigid sets, or `g` in a rigid set and the other node fixed: "same" goes to the compare
    ///   (label 69), else to the test of the radii (label 62).
    /// - `g` not fixed, or `g` fixed and the other node not in a rigid set: "same" is redundant (label 74), else the
    ///   recursion.
    /// - `g` fixed and the other node in a rigid set: as the first case.
    ///
    /// The label 69: a contradicted radius goes on. Different radii give slot 29 (`set_status(2)`) of the d node.
    /// Equal radii are redundant. The label 74: a contradicted radius goes on, else redundant. The label 62: different
    /// radii recurse. Equal radii make the d node passive (the first pass) or prune it, and then recurse.
    #[allow(clippy::too_many_arguments)]
    fn equal_radius_bond(
        &mut self,
        g: Id<GNode>,
        h: Id<super::nodes::Bond>,
        a1: i32,
        a2: bool,
        contradicted: bool,
        visited: &mut i32,
        st: &mut RadiiState,
    ) -> Id<super::nodes::Bond> {
        let mark = if a1 > 0 { a1 + 1 } else { a1 - 1 };
        let d = self.bonds[h].d_node;
        let other = self.other_node(h);
        let class = self.g_nodes[other].classes[2];
        let same = class == a1 || class == mark;
        let (g_rigid, o_rigid) = (self.in_rigid_set(g), self.in_rigid_set(other));
        let compare = if g_rigid && (o_rigid || self.fixed_140(other)) {
            Some(same)
        } else if !self.fixed_140(g) || !o_rigid {
            None
        } else {
            Some(same)
        };
        let recurse = |s: &mut Self, h: Id<super::nodes::Bond>, visited: &mut i32, st: &mut RadiiState| {
            s.partition_equal_radii_internal(other, a1, a2, Some(d), st);
            *visited += 1;
            h
        };
        match compare {
            // The label 69.
            Some(true) => {
                if contradicted {
                    *visited += 1;
                    h
                } else if !self.equal_radius_values(g, other, Radius::Circle) {
                    self.set_d_status(d, 2);
                    *visited += 1;
                    h
                } else {
                    self.redundant_radius(d, h, a2, visited)
                }
            }
            // The label 62.
            Some(false) => {
                if !self.equal_radius_values(g, other, Radius::Circle) {
                    return recurse(self, h, visited, st);
                }
                let next = self.next_bond(h);
                if a2 {
                    self.make_passive(d);
                    *visited -= 1;
                } else if self.prune_d_node(d, NodeStatus::Pruned) {
                    *visited -= 1;
                }
                let h = self.bonds[next]
                    .links
                    .prev()
                    .expect("a bond of a circular list has a previous bond");
                recurse(self, h, visited, st)
            }
            // The label 74, or the recursion.
            None if same => {
                if contradicted {
                    *visited += 1;
                    h
                } else {
                    self.redundant_radius(d, h, a2, visited)
                }
            }
            None => recurse(self, h, visited, st),
        }
    }

    /// The flood test of the unit tests: the members of the list walk of `g`. O(n).
    #[cfg(test)]
    fn walk_of(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        self.list_walk(g)
    }
}

#[cfg(test)]
mod tests {
    use super::Radius;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    /// Three circles of the main partition with the radii 1, 1, and 2. Return the system and the g nodes.
    fn three_circles() -> (
        System<TestApp>,
        Vec<crate::model::arena::Id<crate::system::nodes::GNode>>,
    ) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Circle([0.0, 0.0], 1.0)),
            (2, Shape::Circle([5.0, 0.0], 1.0)),
            (3, Shape::Circle([9.0, 0.0], 2.0)),
        ]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a circle"))
            .collect();
        (s, g)
    }

    /// The walk of a node of a partition list goes from the next node round to the node before it, and has no set.
    #[test]
    fn the_walk_of_a_partition_node_reads_the_other_nodes() {
        let (s, g) = three_circles();
        let mut walk = s.walk_of(g[0]);
        walk.sort();
        let mut others = vec![g[1], g[2]];
        others.sort();
        assert_eq!(walk, others);
        assert!(!s.in_rigid_set(g[0]));
    }

    /// The flood of a fixed circle gives its class to each other fixed circle of its list with the same radius, and
    /// not to a free circle or to a circle with a different radius.
    #[test]
    fn the_flood_of_a_fixed_circle_takes_the_fixed_circles_of_its_radius() {
        let (mut s, g) = three_circles();
        for &x in &g {
            s.g_nodes[x].fixed = crate::system::nodes::FixedState::FIXED;
        }
        s.unbreakable_class(g[0], Radius::Circle, 7);
        let classes: Vec<_> = g.iter().map(|&x| s.g_nodes[x].classes[2]).collect();
        assert_eq!(classes, [7, 7, 0]);
        let (mut s, g) = three_circles();
        s.g_nodes[g[0]].fixed = crate::system::nodes::FixedState::FIXED;
        s.unbreakable_class(g[0], Radius::Circle, 7);
        let classes: Vec<_> = g.iter().map(|&x| s.g_nodes[x].classes[2]).collect();
        assert_eq!(classes, [7, 0, 0]);
    }
}
