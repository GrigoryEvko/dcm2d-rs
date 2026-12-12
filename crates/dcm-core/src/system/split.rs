//! `DCM2_split` (constructor 0x9ba110): the triconnected split of the constraint graph that
//! `DCM2_split_reducible` (0x9c2ea0) uses (task B.5, part c).
//!
//! # What the split computes
//!
//! A split object makes a graph from the geometry nodes of one connected component of the constraint graph:
//!
//! - A vertex (`DCM2_split_vertex`, 0x98 bytes) for each class of splitting-equivalent geometry nodes
//!   (`DCM2_d_node::splitting_equivalence`, 0x406060). The geometry nodes of one class have the same vertex (g +280).
//! - An edge (`DCM2_split_edge`, 0x78 bytes) for each permitted d node (slot 3, `d_allowed`) between two vertices.
//! - Two virtual vertices for the fixed geometries (`create_fixed_tree`, 0x9bb8d0): a class with a fixed geometry
//!   gets a frond to the first virtual vertex, and also to the second when the walk gets to it through a bond.
//!
//! `create_tree` (0x9ba830) makes the graph with a depth-first walk. It also writes the low points of
//! Hopcroft–Tarjan. `order_adjacency_vectors` (0x9b58b0) sorts each adjacency list by the value φ of the algorithm.
//! `explore_the_tree` (0x9b4c20) gives the new numbers and identifies the first edge of each path. `split_the_tree`
//! (0x9be460) finds the cut vertices and the separation pairs, and puts the edges into components
//! (`DCM2_split_component`). A component of the type 0 (one point) or 1 (two points) that is splittable becomes a
//! split node (`split_off_one_point`, `split_off_two_point`). A component of the type 2 stays.
//!
//! A separation pair puts a virtual edge into each of its two components (`make_virtual_pair`, 0x9bc300). The two
//! virtual edges are partners (+88), have no bond, and are only in the list +4376 ([`Split::extra_edges`]). A
//! virtual edge between the two vertices of the pair takes the place of the edges of the new component on ESTACK.
//!
//! # The objects of `DCM2_split_reducible`
//!
//! The function makes three objects in sequence. Each object is a subclass with a different vtable:
//!
//! | Object | Class | vtable | `d_allowed` (slot 3) |
//! |---|---|---|---|
//! | 1 | `DCM2_split_with_angles` | 0xd99540 | `DCM2_split::d_allowed` (0x9b5cd0) |
//! | 2 | `DCM2_split_without_angles` | 0xd993a8 | `DCM2_split_without_angles::d_allowed` (0x9b6bb0) |
//! | 3 | `DCM2_split_line_set` | 0xd994b8 | `DCM2_split_without_angles::d_allowed` (0x9b6bb0) |
//!
//! The slots, measured with `gdb`: 0 `line_set`, 1 `split_connected_component`, 2 `translation_only`, 3
//! `d_allowed`, 4 `blocking`, 5 `lowpts_on_tree_arc`, 6 `lowpts_on_frond`, 7 `order_adjacency_vectors`, 8
//! `explore_the_tree`, 9 `pass_down_tree_arc`, 10 `back_over_tree_arc`, 11 `pass_down_frond`, 12
//! `same_splitting_node`, 13 `start_of_component`, and 14 `split_articulation_pairs`. The objects 1 and 2 use the
//! functions of `DCM2_split` for the slots 4 to 14. The line set object has its own functions.
//!
//! # The representation in the port
//!
//! The vertices and the edges are in vectors of the split object, and an index is their identity. Each list of the
//! original (`DCM2_node_list`) is a vector with the head first. A new node goes before the old head
//! (`DCM2_node::DCM2_node`, 0x730330), as a move without a position does. The pointer g +280 of the original is the
//! map [`Split::vertex_of`].

use std::collections::{BTreeMap, BTreeSet};

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, FixedState, GNode};
use super::split_line_set::LineSetNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// The type bits of the set geometries (`DCM2_set_g_node`).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The type bits of the nodes that are not a geometry: `split_connected_component` (0x9c2310) does not split them.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// The geometry type 1: a line.
const LINE: i32 = 1;
/// The part of [`RECURSION_BUDGET`] that one level of `get_max_line_set` (0x9b8390) uses.
const LINE_SET_LEVEL_COST: i32 = 80;

/// The state of one walk of the line set object: the nodes of the path (a `DCM2_flagged_nodes` that the walk pushes
/// and pops) and the d nodes with the flag of `DCM2_d_node::second_visit` (0x40c360). The first visit of a d node
/// gives the flag, and the second visit removes it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LineSetWalk {
    /// The nodes of the path, from the start
    pub path: Vec<Id<GNode>>,
    /// The d nodes with the flag
    pub visited: BTreeSet<Id<DNode>>,
}
/// The recursion budget of the system (+2672, written 400000 by the partition constructor 0x63f3eb). Each level of
/// `create_tree` takes 120 from it.
const RECURSION_BUDGET: i32 = 400_000;
/// The part of [`RECURSION_BUDGET`] that one level of `create_tree` (0x9ba830) uses.
const LEVEL_COST: i32 = 120;

/// Panic for a branch of the split that the scenarios of task B.5 do not take.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of DCM2_split comes with task B.5")
}

/// The three subclasses of `DCM2_split` that `DCM2_split_reducible` (0x9c2ea0) makes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SplitKind {
    /// `DCM2_split_with_angles` (vtable 0xd99540): each permitted d node is an edge
    WithAngles,
    /// `DCM2_split_without_angles` (vtable 0xd993a8): an angle d node is not an edge
    WithoutAngles,
    /// `DCM2_split_line_set` (vtable 0xd994b8): the sets of lines
    LineSet,
}

/// The argument `from` (the bond that the walk comes through) of `DCM2_split::create_tree` (0x9ba830).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum TreeFrom {
    /// A null pointer: the start of a walk
    Root,
    /// A bond of the walk
    Bond(Id<Bond>),
    /// The fake pointer 1 of `connect_offset_tree` (0x9ba580): the walk comes through a bond for the virtual fronds,
    /// but no bond is equal to it
    Offset,
}

/// The index of a vertex in [`Split::vertices`].
pub type VertexId = usize;
/// The index of an edge in [`Split::edges`].
pub type EdgeId = usize;

/// `DCM2_split_vertex` (0x98 bytes, the constructors are inline in `create_tree` 0x9ba830 and `create_fixed_tree`
/// 0x9bb8d0).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Vertex {
    /// The geometry node (+56). A virtual vertex has the fixed geometry of `create_fixed_tree`.
    pub g: Id<GNode>,
    /// The number (+64): the creation number, then the number of `explore_the_tree`
    pub number: i32,
    /// The first low point (+72)
    pub lowpt1: VertexId,
    /// The second low point (+80)
    pub lowpt2: VertexId,
    /// The first vertex that `explore_the_tree` finds with a frond to this vertex (+88)
    pub frond_source: Option<VertexId>,
    /// The target of the first edge that does not go back to the father (+96). The constructor writes the vertex.
    pub first_target: VertexId,
    /// The last child that does not start a component (+104). The constructor writes the vertex.
    pub last_child: VertexId,
    /// The tree arc from the father (+112)
    pub father: Option<EdgeId>,
    /// The degree (+120): the number of edges at the vertex
    pub degree: i32,
    /// The number of descendants with the vertex (+124)
    pub descendants: i32,
    /// The number of edges of the adjacency list (+128)
    pub adjacency_count: i32,
    /// The adjacency list (+136): the edges from this vertex, the head first
    pub adjacency: Vec<EdgeId>,
}

/// `DCM2_split_edge` (0x78 bytes, the constructors are inline in the functions that make an edge).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Edge {
    /// The bond of the d node (+56). A virtual edge has no bond.
    pub bond: Option<Id<Bond>>,
    /// The edge starts a path (+64): `explore_the_tree` writes it
    pub starts_path: bool,
    /// The vertex at the start (+72)
    pub from: VertexId,
    /// The vertex at the end (+80)
    pub to: VertexId,
    /// The type (+112). The constructors write 0.
    pub kind: i32,
    /// The component of the edge (+96): `DCM2_split_component::add_edge` writes it
    pub component: Option<ComponentId>,
    /// The virtual partner (+88): the other edge of the pair of `make_virtual_pair` (0x9bc300). An edge with a
    /// partner is a virtual edge.
    pub partner: Option<EdgeId>,
    /// The copy (+104): the edge that takes the bond and the type of this tree arc, when the type-1 pair of
    /// `split_articulation_pairs` (0x9bc4c0) makes this tree arc virtual
    pub copy: Option<EdgeId>,
}

/// The index of a component in [`Split::components`].
pub type ComponentId = usize;

/// The test of [`Split::merge_components`] with t nodes: `true` if the component of the split can split off
/// (`one_point_splittable` or `two_point_splittable`).
pub type TSplittable<'a> = &'a dyn Fn(&Split, ComponentId) -> bool;

/// `DCM2_split_component` (0x470 bytes, the constructors are inline in `split_at_articulation` 0x9bdd40 and
/// `split_articulation_pairs` 0x9bc4c0).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Component {
    /// The edges (the stack at +56 with its top at +1088 and its count at +1096): the last edge is the top
    pub edges: Vec<EdgeId>,
    /// The number of edges that `add_edge` added (+1112)
    pub added: i32,
    /// The split-off type (+1116): 1 at the start, 2 after the fourth edge, 0 for a single edge
    pub split_off: i32,
    /// The type (+1120): 0 one point, 1 two points, 2 not splittable at the root
    pub kind: i32,
    /// The father edge (+1128)
    pub father: Option<EdgeId>,
}

/// A triple (h, a, b) of the stack TSTACK of Hopcroft–Tarjan (24 bytes at +1224, the top at +4304, the count at
/// +4312). A triple with no `a` is the end-of-stack mark.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Triple {
    /// The highest number h (+0)
    pub h: i32,
    /// The vertex a (+8)
    pub a: Option<VertexId>,
    /// The vertex b (+16)
    pub b: Option<VertexId>,
}

/// The flagged nodes of `DCM2_split_reducible` (`DCM2_split_flagged_g_nodes`, the object at the stack +0x1180). The
/// three split objects use the same object. `DCM2_flagged_nodes_base::push` (0x500660) puts a node with no flag on the stack
/// and gives it the flag.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SplitFlags {
    /// The nodes with the flag, in the sequence of the pushes
    pub stack: Vec<Id<GNode>>,
}

impl SplitFlags {
    /// The node has the flag. O(n).
    #[must_use]
    pub fn contains(&self, g: Id<GNode>) -> bool {
        self.stack.contains(&g)
    }

    /// `DCM2_flagged_nodes_base::push(g)` (0x500660): give the flag to a node with no flag. O(n).
    pub fn push(&mut self, g: Id<GNode>) {
        if !self.contains(g) {
            self.stack.push(g);
        }
    }
}

/// A `DCM2_split` object: the state of one split.
#[derive(Clone, Debug)]
pub struct Split {
    /// The subclass
    pub kind: SplitKind,
    /// The byte +24: the recursion budget of `create_tree` stopped the split
    pub stopped: bool,
    /// The vertices (the list +4328 holds them, the head first in [`Self::vertex_list`])
    pub vertices: Vec<Vertex>,
    /// The order of the vertex list +4328, the head first
    pub vertex_list: Vec<VertexId>,
    /// The edges
    pub edges: Vec<Edge>,
    /// The byte +4396: the next edge of `explore_the_tree` starts a path
    pub path_start: bool,
    /// The dword +4392: the vertex count, then the next number of `explore_the_tree`
    pub count: i32,
    /// The two virtual vertices of `create_fixed_tree` (+4400 and +4408)
    pub fake: [Option<VertexId>; 2],
    /// The pointer g +280 of the original: the vertex of each geometry node of the split
    pub vertex_of: BTreeMap<Id<GNode>, VertexId>,
    /// The components
    pub components: Vec<Component>,
    /// The order of the component list +4344, the head first
    pub component_list: Vec<ComponentId>,
    /// The edge stack ESTACK (+168, the top at +1200, the count at +1208): the last edge is the top
    pub edge_stack: Vec<EdgeId>,
    /// The stack TSTACK of the triples: the last triple is the top
    pub tstack: Vec<Triple>,
    /// The dword +5488 of the line set object: the parallel class of its present walk
    pub class: i32,
    /// The type and the parallel class of each geometry node, which the slots of the line set object read
    pub line_set_nodes: BTreeMap<Id<GNode>, LineSetNode>,
    /// The flag object of `DCM2_split_reducible` in the map +32 of the flag operations, during the class walk of the
    /// line set object
    pub map_flags: SplitFlags,
    /// The list of the edges that are not in an adjacency list (+4376), the head first: the virtual edges of
    /// `make_virtual_pair` (0x9bc300) and the copies of the tree arcs
    pub extra_edges: Vec<EdgeId>,
    /// The list "g_new" (+88): the split children of `make_split_child`, the head first. `DCM2_split_reducible`
    /// (0x9c2ea0) makes the list, and moves its nodes to `unresolved_list` after the walks of the object.
    pub g_new: Option<Id<crate::model::list::NodeList<GNode>>>,
    /// The stack of the markers (+80, the stack v324 of `DCM2_split_reducible`): the last item is the top. The three
    /// objects of `DCM2_split_reducible` use the same stack, thus the port moves it from one object to the next.
    pub markers: Vec<Id<GNode>>,
    /// The partition of the lists of the caller (+112 to +152): its unresolved, unknown, resolved, and unresolvable
    /// lists, and its system dimension and system radius lists
    pub partition: Option<Id<Partition>>,
    /// The edges that `DCM2_split_component::merge` (0x9b9770) erased. The port keeps their index, and a read of an
    /// erased edge stops the port.
    pub erased_edges: BTreeSet<EdgeId>,
}

impl Split {
    /// The constructor `DCM2_split::DCM2_split` (0x9ba110) with the vtable of `kind`, and its call of `reset`. O(1).
    ///
    /// The constructor also copies the map of the flag operations (+40), keeps the lists of the caller (+112 to
    /// +152), and puts its list "g_new" (+88) on the stack of the system (+1304). The port does not keep these
    /// items: the split nodes of `split_off_one_point` and `split_off_two_point` come with task B.5.
    #[must_use]
    pub const fn new(kind: SplitKind) -> Self {
        Self {
            kind,
            stopped: false,
            vertices: Vec::new(),
            vertex_list: Vec::new(),
            edges: Vec::new(),
            path_start: true,
            count: 0,
            fake: [None, None],
            vertex_of: BTreeMap::new(),
            components: Vec::new(),
            component_list: Vec::new(),
            edge_stack: Vec::new(),
            tstack: Vec::new(),
            class: 0,
            line_set_nodes: BTreeMap::new(),
            map_flags: SplitFlags { stack: Vec::new() },
            extra_edges: Vec::new(),
            g_new: None,
            markers: Vec::new(),
            partition: None,
            erased_edges: BTreeSet::new(),
        }
    }

    /// The inline constructor of a vertex for `g`: the number is the vertex count after its increment, the two low
    /// points are the vertex, and the vertex goes to the head of the vertex list. O(n) for the list.
    pub fn new_vertex(&mut self, g: Id<GNode>) -> VertexId {
        let v = self.vertices.len();
        self.count += 1;
        self.vertices.push(Vertex {
            g,
            number: self.count,
            lowpt1: v,
            lowpt2: v,
            frond_source: None,
            first_target: v,
            last_child: v,
            father: None,
            degree: 0,
            descendants: 1,
            adjacency_count: 0,
            adjacency: Vec::new(),
        });
        self.vertex_list.insert(0, v);
        v
    }

    /// The inline constructor of an edge from `from` to `to`: the edge goes to the head of the adjacency list of
    /// `from`. The caller changes the counts. O(n) for the list.
    pub fn new_edge(&mut self, from: VertexId, to: VertexId, bond: Option<Id<Bond>>) -> EdgeId {
        let e = self.edges.len();
        self.edges.push(Edge {
            bond,
            starts_path: false,
            from,
            to,
            kind: 0,
            component: None,
            partner: None,
            copy: None,
        });
        self.vertices[from].adjacency.insert(0, e);
        e
    }

    /// The inline constructor of an edge in the list +4376 (`make_virtual_pair` 0x9bc300 and
    /// `split_articulation_pairs` 0x9bc4c0): an edge from `from` to `to` with no bond, no partner, and the type 0.
    /// The edge goes to the head of the list, and to no adjacency list. O(n) for the list.
    pub fn new_extra_edge(&mut self, from: VertexId, to: VertexId) -> EdgeId {
        let e = self.edges.len();
        self.edges.push(Edge {
            bond: None,
            starts_path: false,
            from,
            to,
            kind: 0,
            component: None,
            partner: None,
            copy: None,
        });
        self.extra_edges.insert(0, e);
        e
    }

    /// `DCM2_split::make_virtual_pair(&e1, &e2, a, b, reverse)` (0x9bc300): two virtual edges, each the partner of
    /// the other. The first goes from `a` to `b`. The second goes from `b` to `a` if `reverse` is set, else from `a`
    /// to `b`. The result is (e1, e2). O(n) for the list +4376.
    pub fn make_virtual_pair(&mut self, a: VertexId, b: VertexId, reverse: bool) -> (EdgeId, EdgeId) {
        let first = self.new_extra_edge(a, b);
        let second = if reverse {
            self.new_extra_edge(b, a)
        } else {
            self.new_extra_edge(a, b)
        };
        self.edges[first].partner = Some(second);
        self.edges[second].partner = Some(first);
        (first, second)
    }

    /// `DCM2_split::make_fake_frond(v, w, kind)` (0x9ba4b0): a frond from `v` to `w` with no bond and the type
    /// `kind`. Slot 6 (`lowpts_on_frond`) comes before the edge. The result is the edge. O(n) for the list.
    pub fn make_fake_frond(&mut self, v: VertexId, w: VertexId, kind: i32) -> EdgeId {
        self.vertices[v].degree += 1;
        self.lowpts_on_frond(v, w);
        let e = self.new_edge(v, w, None);
        self.vertices[v].adjacency_count += 1;
        self.vertices[w].degree += 1;
        self.edges[e].kind = kind;
        e
    }

    /// The number (+64) of the vertex `v`. O(1).
    #[must_use]
    pub fn number(&self, v: VertexId) -> i32 {
        self.vertices[v].number
    }

    /// `DCM2_split::blocking(v)` (slot 4, 0x9b4b40): `false` for the objects 1 and 2. The line set object has its
    /// own function ([`Self::line_set_blocking`], 0x9b4b50). O(log n).
    #[must_use]
    pub fn blocking(&self, v: VertexId) -> bool {
        self.kind == SplitKind::LineSet && self.line_set_blocking(v)
    }

    /// `DCM2_split::lowpts_on_frond(v, w)` (slot 6, 0x9b4b80) for a frond from `v` to `w`. O(1).
    ///
    /// A vertex `w` with a number less than the first low point of `v` becomes the first low point, and the old first
    /// low point becomes the second. A number between the two low points makes `w` the second low point. The line set
    /// object has its own function ([`Self::line_set_lowpts_on_frond`], 0x9b5d90).
    pub fn lowpts_on_frond(&mut self, v: VertexId, w: VertexId) {
        if self.kind == SplitKind::LineSet {
            self.line_set_lowpts_on_frond(v, w);
            return;
        }
        let n = self.number(w);
        let low1 = self.vertices[v].lowpt1;
        if self.number(low1) > n {
            self.vertices[v].lowpt1 = w;
            self.vertices[v].lowpt2 = low1;
        } else if self.number(low1) < n && self.number(self.vertices[v].lowpt2) > n {
            self.vertices[v].lowpt2 = w;
        }
    }

    /// `DCM2_split::lowpts_on_tree_arc(v, c)` (slot 5, 0x9b4bc0) for the tree arc from `v` to its child `c`. The line
    /// set object has its own function ([`Self::line_set_lowpts_on_tree_arc`], 0x9b65b0). O(1).
    pub fn lowpts_on_tree_arc(&mut self, v: VertexId, c: VertexId) {
        if self.kind == SplitKind::LineSet {
            self.line_set_lowpts_on_tree_arc(v, c);
            return;
        }
        let [l1, l2] = [self.vertices[v].lowpt1, self.vertices[v].lowpt2];
        let [c1, c2] = [self.vertices[c].lowpt1, self.vertices[c].lowpt2];
        let [n1, n2, m1, m2] = [l1, l2, c1, c2].map(|x| self.number(x));
        if n1 > m1 {
            self.vertices[v].lowpt1 = c1;
            self.vertices[v].lowpt2 = if n1 >= m2 { c2 } else { l1 };
        } else if n1 == m1 {
            self.vertices[v].lowpt2 = if n2 >= m2 { c2 } else { l2 };
        } else {
            self.vertices[v].lowpt2 = if n2 >= m1 { c1 } else { l2 };
        }
    }

    /// `DCM2_split::start_of_component(v, c)` (slot 13, 0x9b4d50): the first low point of the child `c` is not less
    /// than `v`. The line set object has its own function ([`Self::line_set_start_of_component`], 0x9b4d60). O(1).
    #[must_use]
    pub fn start_of_component(&self, v: VertexId, c: VertexId) -> bool {
        if self.kind == SplitKind::LineSet {
            return self.line_set_start_of_component(v, c);
        }
        self.number(self.vertices[c].lowpt1) >= self.number(v)
    }

    /// `DCM2_split::order_adjacency_vectors()` (slot 7, 0x9b58b0): a bucket sort of the edges by φ. O(n + e).
    ///
    /// A tree arc from v to w gets φ = 3·lowpt1(w), plus 2 if lowpt2(w) is not less than v. A frond from v to w gets
    /// φ = 3·w + 1. The vertices from the head of the vertex list move each edge, from the head of its adjacency
    /// list, to the head of its bucket. Then the buckets from the highest φ move each edge, from the head, to the head
    /// of the adjacency list of its start vertex. The line set object has its own function
    /// ([`Self::line_set_order_adjacency_vectors`], 0x9b5a90).
    pub fn order_adjacency_vectors(&mut self) {
        if self.kind == SplitKind::LineSet {
            self.line_set_order_adjacency_vectors();
            return;
        }
        if self.vertex_list.is_empty() {
            return;
        }
        let size = usize::try_from(3 * self.count + 2).expect("a vertex count that is not negative");
        let mut buckets: Vec<Vec<EdgeId>> = vec![Vec::new(); size];
        for &v in &self.vertex_list {
            for e in std::mem::take(&mut self.vertices[v].adjacency) {
                let Edge { from, to, .. } = self.edges[e];
                let phi = if self.number(from) < self.number(to) {
                    let w = &self.vertices[to];
                    let base = 3 * self.number(w.lowpt1);
                    if self.number(from) <= self.number(w.lowpt2) {
                        base + 2
                    } else {
                        base
                    }
                } else {
                    3 * self.number(to) + 1
                };
                let index = usize::try_from(phi - 1).expect("a value φ of 1 or more");
                buckets[index].insert(0, e);
            }
        }
        for bucket in buckets.into_iter().rev() {
            for e in bucket {
                let from = self.edges[e].from;
                self.vertices[from].adjacency.insert(0, e);
            }
        }
    }

    /// `DCM2_split::explore_the_tree(v)` (slot 8, 0x9b4c20): the walk that gives the new numbers in the reverse
    /// sequence of the finish, and identifies the first edge of each path. O(n + e) for the full walk.
    ///
    /// The walk sets +96 to the target of the first edges, until an edge does not go back to the father vertex. A
    /// tree arc to a child that does not start a component writes the child at +104, then the walk goes into the
    /// child. A frond writes `v` at +88 of its target, if +88 is empty, and the next edge starts a path. The function of
    /// the line set object (0x9b4d30) is empty.
    pub fn explore_the_tree(&mut self, v: VertexId) {
        if self.kind == SplitKind::LineSet {
            return;
        }
        let mut found = false;
        let mut i = 0;
        let mut count = self.vertices[v].adjacency_count;
        while i < count {
            let e = self.vertices[v].adjacency[usize::try_from(i).expect("a positive index")];
            let to = self.edges[e].to;
            if !found {
                self.vertices[v].first_target = to;
                let father = self.vertices[v].father.map_or(v, |f| self.edges[f].from);
                found = father != to;
            }
            if self.path_start {
                self.path_start = false;
                self.edges[e].starts_path = true;
            }
            i += 1;
            if self.number(self.edges[e].from) < self.number(to) {
                if !self.start_of_component(v, to) {
                    self.vertices[v].last_child = to;
                }
                self.explore_the_tree(to);
                count = self.vertices[v].adjacency_count;
            } else {
                if self.vertices[to].frond_source.is_none() {
                    self.vertices[to].frond_source = Some(v);
                }
                self.path_start = true;
            }
        }
        if count == 0 {
            self.path_start = true;
        }
        self.vertices[v].number = self.count;
        self.count -= 1;
    }

    /// The end of `DCM2_split::reset()` (0x9b9e70) for the vertices and edges: the split removes its graph. O(n).
    ///
    /// The original clears g +280 of each geometry node of each vertex and of its equivalent nodes, and erases the
    /// vertices, the edges, the extra edges (+4376), and the components (+4344). Then the byte +4396 is 1, the count
    /// +4392 and the byte +24 are 0, and the two virtual vertices are null.
    pub fn reset(&mut self) {
        self.vertex_of.clear();
        self.vertices.clear();
        self.vertex_list.clear();
        self.edges.clear();
        self.extra_edges.clear();
        self.erased_edges.clear();
        self.components.clear();
        self.component_list.clear();
        self.path_start = true;
        self.count = 0;
        self.stopped = false;
        self.fake = [None, None];
    }

    /// The father vertex of `v`: the start of the tree arc +112, or `v` for the root. O(1).
    #[must_use]
    pub fn father_vertex(&self, v: VertexId) -> VertexId {
        self.vertices[v].father.map_or(v, |e| self.edges[e].from)
    }

    /// `DCM2_split::same_splitting_node(v, w)` (slot 12, 0x9b4d80): `v` and `w` are the same vertex. The line set
    /// object has its own function ([`Self::line_set_same_splitting_node`], 0x9b6650). O(log n).
    #[must_use]
    pub fn same_splitting_node(&self, v: VertexId, w: VertexId) -> bool {
        if self.kind == SplitKind::LineSet {
            return self.line_set_same_splitting_node(v, w);
        }
        v == w
    }

    /// The inline constructor of a component (decompiled lines 9 to 18 of `split_at_articulation`, 0x9bdd40): the
    /// component goes to the head of the component list. O(n) for the list.
    pub fn new_component(&mut self, kind: i32) -> ComponentId {
        let c = self.components.len();
        self.components.push(Component {
            edges: Vec::new(),
            added: 0,
            split_off: 1,
            kind,
            father: None,
        });
        self.component_list.insert(0, c);
        c
    }

    /// The inline constructor of a component of the type 1 (two points) in `split_articulation_pairs` (0x9bc4c0):
    /// the dword pair +1116 is 0x100000001 for a polygon (split-off 1) and 0x100000000 for a bond (split-off 0).
    /// O(n) for the list.
    pub(super) fn new_pair_component(&mut self, split_off: i32) -> ComponentId {
        let c = self.new_component(1);
        self.components[c].split_off = split_off;
        c
    }

    /// `DCM2_split_component::add_edge(e)` (0x9b95f0): put `e` on the top of the edges of `c`. The fourth edge
    /// changes the split-off type 1 to 2. O(1).
    pub fn add_edge(&mut self, c: ComponentId, e: EdgeId) {
        let component = &mut self.components[c];
        component.added += 1;
        component.edges.push(e);
        self.edges[e].component = Some(c);
        if component.split_off == 1 && component.added > 3 {
            component.split_off = 2;
        }
    }

    /// `add_edge` of a component, then 1 less in the degrees of the two ends of `e`. O(1).
    fn add_edge_to_component(&mut self, c: ComponentId, e: EdgeId) {
        self.add_edge(c, e);
        let Edge { from, to, .. } = self.edges[e];
        self.vertices[from].degree -= 1;
        self.vertices[to].degree -= 1;
    }

    /// `DCM2_split::add_triple_to_tstack(h, a, b)` (0x9bbfa0): remove the triples on the top of TSTACK with an `a`
    /// after the vertex `a`, then put (y, a, b') on TSTACK. y is the signed maximum of `h` and the h of the removed
    /// triples. b' is the b of the last removed triple, or `b`. The end mark stops the removal. O(t) in the removed
    /// triples.
    pub fn add_triple_to_tstack(&mut self, h: i32, a: VertexId, b: VertexId) {
        let mut y = h;
        let mut last = b;
        while let Some(&Triple {
            h: top_h,
            a: Some(top_a),
            b: top_b,
        }) = self.tstack.last()
        {
            if self.number(top_a) <= self.number(a) {
                break;
            }
            self.tstack.pop();
            y = y.max(top_h);
            last = top_b.expect("a triple with an a (+8) has a b (+16)");
        }
        self.tstack.push(Triple {
            h: y,
            a: Some(a),
            b: Some(last),
        });
    }

    /// `DCM2_split::pass_down_tree_arc(e, v, w)` (slot 9, 0x9bc190): the first edge of a path puts a triple and the
    /// end mark on TSTACK. O(t) in the triples that [`Self::add_triple_to_tstack`] removes.
    ///
    /// If `w` does not start a component (slot 13), the triple is (number(w) + descendants(w) − 1, lowpt1(w), v).
    /// The slots 9, 10, and 11 of the line set object are the empty function 0x9b4d40.
    pub fn pass_down_tree_arc(&mut self, e: EdgeId, v: VertexId, w: VertexId) {
        if self.kind == SplitKind::LineSet || !self.edges[e].starts_path {
            return;
        }
        if !self.start_of_component(v, w) {
            let child = &self.vertices[w];
            let h = child.number + child.descendants - 1;
            self.add_triple_to_tstack(h, child.lowpt1, v);
        }
        self.tstack.push(Triple { h: 0, a: None, b: None });
    }

    /// `DCM2_split::pass_down_frond(e, v, w)` (slot 11, 0x9b7550): the first edge of a path removes the triples with
    /// an `a` after `w`, and puts (y, w, b) on TSTACK. y is the highest h of the removed triples and the number of
    /// `v`, and b is the last removed b, or `v`. The function of the line set object (0x9b4d40) is empty. O(t) in the
    /// removed triples.
    pub fn pass_down_frond(&mut self, e: EdgeId, v: VertexId, w: VertexId) {
        if self.kind == SplitKind::LineSet || !self.edges[e].starts_path {
            return;
        }
        let mut y = self.number(v);
        let mut b = v;
        while let Some(&Triple {
            h,
            a: Some(a),
            b: Some(top_b),
        }) = self.tstack.last()
        {
            if self.number(a) <= self.number(w) {
                break;
            }
            self.tstack.pop();
            y = y.max(h);
            b = top_b;
        }
        self.tstack.push(Triple {
            h: y,
            a: Some(w),
            b: Some(b),
        });
    }

    /// `DCM2_split::back_over_tree_arc(e, v, w)` (slot 10, 0x9b51c0): the first edge of a path removes the triples
    /// to the end mark. Then, if `w` does not start a component, the triples (h, a, b) with a < v < b and h less
    /// than the first frond source of `v` go. The function of the line set object (0x9b4d40) is empty. O(t).
    pub fn back_over_tree_arc(&mut self, e: EdgeId, v: VertexId, w: VertexId) {
        if self.kind == SplitKind::LineSet {
            return;
        }
        if self.edges[e].starts_path {
            while let Some(top) = self.tstack.pop() {
                if top.a.is_none() {
                    break;
                }
            }
        }
        if self.start_of_component(v, w) {
            return;
        }
        while let Some(&Triple {
            h,
            a: Some(a),
            b: Some(b),
        }) = self.tstack.last()
        {
            let Some(source) = self.vertices[v].frond_source else {
                break;
            };
            let n = self.number(v);
            if self.number(a) >= n || n >= self.number(b) || h >= self.number(source) {
                break;
            }
            self.tstack.pop();
        }
    }

    /// `DCM2_split::split_articulation_pairs(v, w)` (slot 14, 0x9bc4c0): the separation pairs of the type 2 and of
    /// the type 1 at the tree arc from `v` to its child `w`. O(e) in the edges that the pairs take from ESTACK.
    ///
    /// 1. The type 2, as a loop. A triple (h, v, b) on the top of TSTACK with `v` as the father of b goes, and the
    ///    loop starts again. Else, if `w` has the degree 2 and a first target after `w`, a new polygon gets the two
    ///    edges on the top of ESTACK ([`Self::pair_of_degree_two`]). Else, a triple (h, v, b) on the top of TSTACK
    ///    gives a new polygon ([`Self::pair_of_tstack`]). Else the loop stops. After a polygon, the virtual tree arc
    ///    goes onto ESTACK, and its end becomes `w` ([`Self::push_virtual_tree_arc`]).
    /// 2. The type 1 ([`Self::pair_of_type_one`]).
    ///
    /// The line set object has its own function ([`Self::line_set_split_articulation_pairs`], 0x9bd1e0).
    pub fn split_articulation_pairs(&mut self, v: VertexId, w: VertexId) {
        if self.kind == SplitKind::LineSet {
            self.line_set_split_articulation_pairs(v, w);
            return;
        }
        let mut w = w;
        // The edge v5 of the original: the last edge that the function read from the top of ESTACK.
        let mut last = None;
        loop {
            let degree_two =
                self.vertices[w].degree == 2 && self.number(self.vertices[w].first_target) > self.number(w);
            let top = self.tstack.last().copied().filter(|t| t.a == Some(v));
            if let Some(Triple { b: Some(b), .. }) = top
                && self.father_vertex(b) == v
            {
                self.tstack.pop();
                continue;
            }
            if !degree_two && top.is_none() {
                break;
            }
            let c = self.new_pair_component(1);
            let (x, second) = if degree_two {
                self.pair_of_degree_two(c, v, &mut last)
            } else {
                self.pair_of_tstack(c, v, &mut last)
            };
            self.push_virtual_tree_arc(v, x, second);
            w = x;
        }
        self.pair_of_type_one(v, w);
    }

    /// The pop of ESTACK in `split_articulation_pairs` (0x9bc4c0): with an empty ESTACK, the original uses the last
    /// edge again. O(1).
    fn pop_or_last(&mut self, last: &mut Option<EdgeId>) -> EdgeId {
        if let Some(e) = self.edge_stack.pop() {
            *last = Some(e);
        }
        last.expect("an edge on ESTACK in split_articulation_pairs (0x9bc4c0)")
    }

    /// The type-2 pair of a vertex of degree 2 (decompiled lines 165 to 198 of 0x9bc4c0): the polygon `c` gets the
    /// two edges on the top of ESTACK and the virtual edge from x to `v`. x is the end of the second edge. If the
    /// top of ESTACK then goes from x to `v`, it makes a bond ([`Self::triple_bond`]). The result is x and the
    /// partner of the virtual edge (x → `v` reversed). O(1).
    pub fn pair_of_degree_two(&mut self, c: ComponentId, v: VertexId, last: &mut Option<EdgeId>) -> (VertexId, EdgeId) {
        let first = self.pop_or_last(last);
        self.add_edge(c, first);
        let second = self.pop_or_last(last);
        self.add_edge(c, second);
        let x = self.edges[second].to;
        self.vertices[v].degree -= 1;
        self.vertices[x].degree -= 1;
        let (e1, e2) = self.make_virtual_pair(x, v, true);
        self.add_edge(c, e1);
        let Some(&top) = self.edge_stack.last() else {
            return (x, e2);
        };
        *last = Some(top);
        if self.edges[top].from == x && self.edges[top].to == v {
            self.edge_stack.pop();
            return (x, self.triple_bond(top, e2, x, v));
        }
        (x, e2)
    }

    /// The type-2 pair of TSTACK (decompiled lines 286 to 364 of 0x9bc4c0): the triple (h, a, b) on the top goes.
    /// The polygon `c` gets the edges on the top of ESTACK with the two ends from a to h, and the virtual edge from b
    /// to a. An edge from a to b, or from b to a, does not go into `c`: the last of them makes a bond
    /// ([`Self::triple_bond`]). The result is b and the partner of the virtual edge. O(e) in the removed edges.
    pub fn pair_of_tstack(&mut self, c: ComponentId, v: VertexId, last: &mut Option<EdgeId>) -> (VertexId, EdgeId) {
        let Some(Triple {
            h,
            a: Some(a),
            b: Some(b),
        }) = self.tstack.pop()
        else {
            unreachable!("split_articulation_pairs (0x9bc4c0) takes a triple with a and b")
        };
        let (na, nb) = (self.number(a), self.number(b));
        let inside = |n: i32| na <= n && n <= h;
        let mut direct = None;
        while let Some(&e) = self.edge_stack.last() {
            *last = Some(e);
            let Edge { from, to, .. } = self.edges[e];
            let (nf, nt) = (self.number(from), self.number(to));
            if !inside(nf) || !inside(nt) {
                break;
            }
            self.edge_stack.pop();
            if (nf, nt) == (na, nb) || (nf, nt) == (nb, na) {
                direct = Some(e);
            } else {
                self.add_edge_to_component(c, e);
            }
        }
        let (e1, e2) = self.make_virtual_pair(b, a, true);
        self.add_edge(c, e1);
        match direct {
            Some(e) => (b, self.triple_bond(e, e2, b, v)),
            None => (b, e2),
        }
    }

    /// The bond of `LABEL_76` in `split_articulation_pairs` (0x9bc4c0): a new bond gets the edge `direct` between x
    /// and `v`, the virtual edge `virtual_edge`, and a new virtual edge from x to `v`. The degrees of `v` and x
    /// decrease by 1. The result is the partner of the new virtual edge. O(1).
    pub fn triple_bond(&mut self, direct: EdgeId, virtual_edge: EdgeId, x: VertexId, v: VertexId) -> EdgeId {
        let bond = self.new_pair_component(0);
        self.add_edge(bond, direct);
        self.add_edge(bond, virtual_edge);
        let (e1, e2) = self.make_virtual_pair(x, v, true);
        self.add_edge(bond, e1);
        self.vertices[v].degree -= 1;
        self.vertices[x].degree -= 1;
        e2
    }

    /// The end of a type-2 pair (decompiled lines 261 to 284 of 0x9bc4c0): the virtual edge `e` from `v` to x goes
    /// onto ESTACK and becomes the tree arc of x. The degrees of `v` and x increase by 1. The first target and the
    /// last child of `v` become x, if x is in the subtree of each. O(1).
    pub fn push_virtual_tree_arc(&mut self, v: VertexId, x: VertexId, e: EdgeId) {
        self.edge_stack.push(e);
        self.vertices[v].degree += 1;
        self.vertices[x].father = Some(e);
        self.vertices[x].degree += 1;
        let nx = self.number(x);
        let in_subtree = |s: &Self, root: VertexId, n: i32| {
            let start = s.number(root);
            start <= n && n < start + s.vertices[root].descendants
        };
        let first = self.vertices[v].first_target;
        if in_subtree(self, v, self.number(first)) && in_subtree(self, first, nx) {
            self.vertices[v].first_target = x;
        }
        if in_subtree(self, self.vertices[v].last_child, nx) {
            self.vertices[v].last_child = x;
        }
    }

    /// The type-1 pair of `split_articulation_pairs` (decompiled lines 385 to 594 of 0x9bc4c0) at the tree arc from
    /// `v` to `w`, with l the first low point of `w`. O(e) in the removed edges.
    ///
    /// The test: lowpt2(w) is not before `v`, and lowpt1(v) is before the father of `v`, or the first target of `v`
    /// is not its last child. Then a new polygon gets the edges on the top of ESTACK with an end in the subtree of
    /// `w`, and the virtual edge from `v` to l. A first target `w` of `v` becomes l.
    ///
    /// If lowpt1(v) is before the father of `v`: an edge from `v` to l on the top of ESTACK makes a bond with the
    /// virtual partner and a new virtual edge. Then, if l is the father of `v`, the tree arc from l to `v` becomes
    /// virtual ([`Self::tree_arc_bond`]), and the function stops. In the other cases, the partner of the virtual
    /// edge goes onto ESTACK, and the degrees of `v` and l increase by 1.
    pub fn pair_of_type_one(&mut self, v: VertexId, w: VertexId) {
        let nv = self.number(v);
        if self.number(self.vertices[w].lowpt2) < nv {
            return;
        }
        let low = self.number(self.vertices[v].lowpt1);
        let father = self.number(self.father_vertex(v));
        if low >= father && self.vertices[v].first_target == self.vertices[v].last_child {
            return;
        }
        let c = self.new_pair_component(1);
        let (nw, size) = (self.number(w), self.vertices[w].descendants);
        let inside = |n: i32| nw <= n && n < nw + size;
        while let Some(&e) = self.edge_stack.last() {
            let Edge { from, to, .. } = self.edges[e];
            if !inside(self.number(from)) && !inside(self.number(to)) {
                break;
            }
            self.edge_stack.pop();
            self.add_edge_to_component(c, e);
        }
        let l = self.vertices[w].lowpt1;
        let (e1, mut second) = self.make_virtual_pair(v, l, false);
        self.add_edge(c, e1);
        if self.vertices[v].first_target == w {
            self.vertices[v].first_target = l;
        }
        if low < father {
            if let Some(&top) = self.edge_stack.last()
                && self.edges[top].from == v
                && self.edges[top].to == l
            {
                self.edge_stack.pop();
                let bond = self.new_pair_component(0);
                self.add_edge(bond, top);
                self.add_edge(bond, second);
                let (e1, e2) = self.make_virtual_pair(v, l, false);
                self.add_edge(bond, e1);
                second = e2;
                self.vertices[v].degree -= 1;
                self.vertices[l].degree -= 1;
            }
            if self.father_vertex(v) == l {
                self.tree_arc_bond(v, second);
                return;
            }
        }
        self.edge_stack.push(second);
        self.vertices[v].degree += 1;
        self.vertices[l].degree += 1;
    }

    /// The bond of the tree arc (decompiled lines 493 to 554 of 0x9bc4c0): a new bond gets a copy of the tree arc t
    /// of `v`, the virtual edge `e`, and a new edge from `v` to the father. The copy takes the bond, the flag +64,
    /// the ends, the type, and the partner of t. Without a partner, t keeps the copy at +104. Then t becomes virtual:
    /// its partner is the new edge. O(1).
    pub fn tree_arc_bond(&mut self, v: VertexId, e: EdgeId) {
        let bond = self.new_pair_component(0);
        self.virtual_tree_arc(bond, v, Some(e));
    }

    /// The tree arc t of `v` becomes virtual in the bond `bond` (`split_articulation_pairs` 0x9bc4c0 and
    /// `make_multiple_bond` 0x9be080): the bond gets a copy of t, then `middle` if it is set, then a new edge from
    /// `v` to the father, which becomes the partner of t. The copy takes the bond, the flag +64, the ends, the type,
    /// and the partner of t. Without a partner, t keeps the copy at +104. O(1).
    pub fn virtual_tree_arc(&mut self, bond: ComponentId, v: VertexId, middle: Option<EdgeId>) {
        let arc = self.vertices[v]
            .father
            .expect("the vertex of the tree arc bond has a father");
        let Edge {
            bond: h,
            starts_path,
            from,
            to,
            kind,
            partner,
            ..
        } = self.edges[arc];
        let copy = self.new_extra_edge(from, to);
        self.edges[copy].starts_path = starts_path;
        if let Some(p) = partner {
            self.edges[copy].partner = Some(p);
            self.edges[p].partner = Some(copy);
            self.edges[arc].partner = None;
        } else {
            self.edges[arc].copy = Some(copy);
        }
        self.edges[copy].bond = h;
        self.edges[copy].kind = kind;
        self.add_edge(bond, copy);
        if let Some(e) = middle {
            self.add_edge(bond, e);
        }
        let reverse = self.new_extra_edge(to, from);
        self.edges[arc].partner = Some(reverse);
        self.edges[reverse].partner = Some(arc);
        self.add_edge(bond, reverse);
    }

    /// `DCM2_split::make_multiple_bond(v, w)` (0x9be080): a new bond (type 1, split-off 0) gets the edges on the top
    /// of ESTACK from `v` to a vertex that is the same splitting node as `w` (slot 12). Each of them takes 1 from the
    /// degrees of `v` and `w`. Then, if `w` is the same splitting node as the father of `v`, the tree arc of `v`
    /// becomes virtual in the bond ([`Self::virtual_tree_arc`]). Else the bond gets a virtual edge from `v` to `w`,
    /// its partner goes onto ESTACK, and the degrees of `v` and `w` increase by 1. O(e) in the removed edges.
    pub fn make_multiple_bond(&mut self, v: VertexId, w: VertexId) {
        let bond = self.new_pair_component(0);
        while let Some(&top) = self.edge_stack.last() {
            let Edge { from, to, .. } = self.edges[top];
            if from != v || !self.same_splitting_node(to, w) {
                break;
            }
            self.edge_stack.pop();
            self.add_edge(bond, top);
            self.vertices[v].degree -= 1;
            self.vertices[w].degree -= 1;
        }
        if self.same_splitting_node(w, self.father_vertex(v)) {
            self.virtual_tree_arc(bond, v, None);
            return;
        }
        let (e1, e2) = self.make_virtual_pair(v, w, false);
        self.add_edge(bond, e1);
        self.edge_stack.push(e2);
        self.vertices[v].degree += 1;
        self.vertices[w].degree += 1;
    }

    /// `DCM2_split::split_at_articulation(v, w)` (0x9bdd40): the cut vertex `v` with its child `w`. A new component
    /// gets the edges of ESTACK in the subtree of `w`, then the tree arc from `v` to `w`. The root 1 with its child 2
    /// gets the type 2 and all edges. O(e) in the edges of the component.
    ///
    /// The split-off type (+1116) starts at 1, and the fourth edge makes it 2 ([`Self::add_edge`]). It becomes 0 if
    /// the component has only the first edge, or if each edge that the loop takes from ESTACK goes from `w` to `v`.
    /// The flag of the loop (r14) stays `true` until one edge does not go from `w` to `v`, and the loop tests each edge
    /// while the flag is `true` (0x9bdf60 and 0x9be030). Measured with `gdb` in the CAD model of the seed 34221 (the
    /// line set walk of the 14th `DCM2_split_reducible`): the second edge from the top goes from `w` to `v`, the third
    /// does not, and the component of the root keeps the split-off type 2.
    pub fn split_at_articulation(&mut self, v: VertexId, w: VertexId) {
        let kind = if self.number(v) == 1 && self.number(w) == 2 {
            2
        } else {
            0
        };
        let c = self.new_component(kind);
        let Some(first) = self.edge_stack.pop() else {
            return;
        };
        let mut father = self.vertices[v].father;
        if father.is_none() && self.vertices[v].adjacency_count > 0 && self.number(v) == 1 {
            let count = usize::try_from(self.vertices[v].adjacency_count).unwrap_or(0);
            father = self.vertices[v].adjacency[..count]
                .iter()
                .copied()
                .find(|&e| self.number(self.edges[e].to) == 2);
        }
        self.components[c].father = father;
        if self.edge_stack.is_empty() {
            self.add_edge_to_component(c, first);
            self.components[c].split_off = 0;
            return;
        }
        let mut single = None;
        let (start, size) = (self.number(w), self.vertices[w].descendants);
        let inside = |n: i32| (start..start + size).contains(&n);
        while let Some(&e) = self.edge_stack.last() {
            let Edge { from, to, .. } = self.edges[e];
            if kind != 2 && !inside(self.number(from)) && !inside(self.number(to)) {
                break;
            }
            self.edge_stack.pop();
            single = Some(single.unwrap_or(true) && from == w && to == v);
            self.add_edge_to_component(c, e);
        }
        self.add_edge_to_component(c, first);
        if single.unwrap_or(true) {
            self.components[c].split_off = 0;
        }
    }

    /// `DCM2_split::split_the_tree(v)` (0x9be460): the walk of Hopcroft–Tarjan that finds the cut vertices and the
    /// separation pairs. O(n + e) for the full walk.
    ///
    /// Each tree arc to a child that does not block goes down with slot 9, then into the child, then onto ESTACK.
    /// Then `split_at_articulation` or slot 14, then slot 10. Each frond goes down with slot 11 and onto ESTACK. A
    /// sequence of edges to one vertex, and a frond to the father, can make a multiple bond necessary
    /// ([`Self::make_multiple_bond`]).
    ///
    /// # Panics
    ///
    /// Where the called functions panic.
    ///
    /// A frond from the root (the number 1) to the vertex with the number 2 is a frond reference. At the end of the
    /// walk of the adjacency list, a frond reference gives [`Self::make_frond_reference`] and no multiple bond.
    pub fn split_the_tree(&mut self, v: VertexId) {
        let count = self.vertices[v].adjacency_count;
        let mut frond_reference = false;
        let mut multiple = false;
        let mut previous = None;
        let mut i = 0;
        while i < count.max(0) {
            let e = self.vertices[v].adjacency[usize::try_from(i).expect("a positive index")];
            let w = self.edges[e].to;
            let same = previous.is_some_and(|p| self.same_splitting_node(w, p));
            if !same && multiple {
                if frond_reference {
                    self.vertices[v].last_child = v;
                } else {
                    let p = previous.expect("a multiple bond follows an edge");
                    self.make_multiple_bond(v, p);
                }
                multiple = false;
            }
            previous = Some(w);
            let from = self.edges[e].from;
            if self.number(w) > self.number(from) && !self.blocking(w) {
                self.pass_down_tree_arc(e, v, w);
                self.split_the_tree(w);
                self.edge_stack.push(e);
                if self.start_of_component(v, w) {
                    self.split_at_articulation(v, w);
                } else {
                    self.split_articulation_pairs(v, w);
                }
                self.back_over_tree_arc(e, v, w);
            } else {
                if self.number(v) == 1 && self.number(w) == 2 {
                    frond_reference = true;
                }
                self.pass_down_frond(e, v, w);
                let father = self.father_vertex(v);
                if !self.same_splitting_node(w, father) {
                    multiple |= same;
                } else if self.number(self.vertices[v].lowpt1) >= self.number(father)
                    && self.number(self.vertices[v].last_child) <= self.number(v)
                {
                } else if self.number(father) == 1 && self.number(v) == 2 {
                    self.vertices[v].last_child = v;
                } else {
                    multiple = true;
                }
                self.edge_stack.push(e);
            }
            i += 1;
        }
        if count > 0 && frond_reference {
            self.make_frond_reference();
            return;
        }
        if count > 0 && multiple {
            let w = previous.expect("a multiple bond follows an edge");
            self.make_multiple_bond(v, w);
        }
    }

    /// `DCM2_split::make_frond_reference()` (0x9bdb30): a new component of the type 2 (+1120) with the split-off type
    /// 1 (+1116) and no father edge goes to the head of the component list. Then each edge of ESTACK, from the top,
    /// goes off ESTACK and onto the component ([`Self::add_edge`]: the count +1112, the component +96 of the edge,
    /// and the split-off type 2 after the fourth edge). The degrees of the vertices do not change. O(e) in the edges
    /// of ESTACK.
    ///
    /// Measured in `x2_comsol_polygon` (step 538, abort 2651): the line set object, with 3 edges on ESTACK.
    pub fn make_frond_reference(&mut self) {
        let c = self.new_component(2);
        while let Some(e) = self.edge_stack.pop() {
            self.add_edge(c, e);
        }
    }

    /// `DCM2_split::merge_components()` (0x9bf850): the merge of the components that the split must not split off.
    /// O(c·e) in the components and their edges.
    ///
    /// The two walks go from the tail of the component list (+4352, its +24) and stop before the head. Thus a list of
    /// one component does not change.
    ///
    /// 1. The first walk acts only on the components of the type 1 (two points). The other component is the component
    ///    of the virtual partner (+88) of the top edge ([`Self::partner_component`]). Two bonds (split-off 0) or two
    ///    polygons (split-off 1) merge.
    /// 2. The second walk. A component of the type 1 has the component of the partner as its other component. A bond
    ///    without two real edges or two virtual edges ([`Self::two_of_a_kind`]) merges, and a bond as the other
    ///    component also. A component of the type 2 or 0 has the component (+96) of its father edge (+1128) as its
    ///    other component. Then, for the types 0 and 1 (`LABEL_39`), the merge occurs if [`Self::invalid_component`]
    ///    of one of the two components is `true`. For the type 0, the merge also occurs if
    ///    `dragged_parametric_point` of one of the two is `true`. Then (`LABEL_19`), with `use_t_nodes` false, the
    ///    component stays. With `use_t_nodes`, a component of the type 0 or 1 merges if `t_splittable` gives `false`.
    ///
    /// `point_drag(g)` gives `None` if `g` is not a point, else `true` if the drag status of the point is not 0.
    /// `regenerated(g)` is `DCM2_g_node::a_regenerated_parametric(g, false)` (0x7953c0). `t_splittable` is `None`
    /// without `use_t_nodes` (0xaf7ca0) of the system of the split (+160). Else it gives, for the split and a
    /// component of the type 0 or 1, `DCM2_split_component::one_point_splittable` (0x9becd0) for the type 0 and
    /// `two_point_splittable` (0x9bf4f0) for the type 1, with the result of slot 2 of the split (`translation_only`)
    /// and the byte +4416 of the split, which the two functions do not read.
    ///
    /// Measured in step 62 of `c8_over_defined_rectangle`: the head of the type 2 and the tail of the type 0 with its
    /// father edge in the head. `invalid_component` of the tail is 0, and no merge occurs.
    ///
    /// Finding of task C.1pm: in the feat session 3592 (the eighth `DCM_evaluate`), the original reads the direction
    /// of the line app#2 at `LABEL_19` (`two_point_splittable`, `DCM2_g_node::splittable_with`, and
    /// `fixed_direction`) as the 133rd `line_direction` of the evaluate.
    ///
    /// Each walk keeps the next component before a merge, and reads the head again after the merge, as the original
    /// does. A merge erases only the component that the walk is on.
    ///
    /// # Panics
    ///
    /// Where [`Self::merge`] and `t_splittable` panic.
    pub fn merge_components(
        &mut self,
        point_drag: impl Fn(Id<GNode>) -> Option<bool>,
        regenerated: impl Fn(Id<GNode>) -> bool,
        t_splittable: Option<TSplittable<'_>>,
    ) {
        let Some(&head) = self.component_list.first() else {
            return;
        };
        let mut head = head;
        let mut next = self.previous_component(head);
        while next != head {
            let c = next;
            next = self.previous_component(c);
            if self.components[c].kind != 1 {
                continue;
            }
            let Some(other) = self.partner_component(c) else {
                continue;
            };
            let pair = (self.components[c].split_off, self.components[other].split_off);
            if pair == (0, 0) || pair == (1, 1) {
                self.merge(c);
                head = self.component_list[0];
            }
        }
        let mut next = self.previous_component(head);
        while next != head {
            let c = next;
            next = self.previous_component(c);
            let kind = self.components[c].kind;
            let other = if kind == 1 {
                let Some(other) = self.partner_component(c) else {
                    continue;
                };
                let weak_bond = |x: ComponentId| self.components[x].split_off == 0 && !self.two_of_a_kind(x);
                if weak_bond(c) || weak_bond(other) {
                    self.merge(c);
                    head = self.component_list[0];
                    continue;
                }
                other
            } else {
                let Some(father) = self.components[c].father.and_then(|e| self.edges[e].component) else {
                    continue;
                };
                if kind == 2 {
                    continue;
                }
                father
            };
            let merge = self.invalid_component(c)
                || self.invalid_component(other)
                || (kind == 0
                    && (self.dragged_parametric_point(c, &point_drag, &regenerated)
                        || self.dragged_parametric_point(other, &point_drag, &regenerated)));
            // LABEL_19 with `use_t_nodes`: a component of the type 0 merges unless `one_point_splittable` (0x9becd0)
            // gives `true`, and a component of the type 1 unless `two_point_splittable` (0x9bf4f0) gives `true`.
            let split_off = !merge && t_splittable.is_none_or(|splittable| splittable(self, c));
            if !split_off {
                self.merge(c);
                head = self.component_list[0];
            }
        }
    }

    /// The component before `c` in the component list (+24 of the component): the next component of a walk from the
    /// tail to the head. The list is a ring, thus the head gives the tail. O(c) in the components of the list.
    ///
    /// # Panics
    ///
    /// If `c` is not in the list: the original then reads an erased component.
    #[must_use]
    pub fn previous_component(&self, c: ComponentId) -> ComponentId {
        let i = self
            .component_list
            .iter()
            .position(|&x| x == c)
            .expect("the walk reads a component that the merge erased (DCM2_split_component, 0x9b9770)");
        let before = i.checked_sub(1).unwrap_or(self.component_list.len() - 1);
        self.component_list[before]
    }

    /// `DCM2_split_component::merge()` (0x9b9770) of the component `c`: its edges go into its other component, and the
    /// erase (slot 21) removes `c` from the component list. O(e) in the edges of the two components.
    ///
    /// 1. A component of the type 1 with edges has its top edge as the virtual edge v6, and the other component is
    ///    the component (+96) of the partner v7 (+88) of v6. Each other type has no virtual edge, and the other
    ///    component is the component of the father edge (+1128). With no other component, nothing occurs.
    /// 2. The edges of the other component go off its stack until v7, which goes off the stack and does not come
    ///    back. Then each edge of `c` from the top, but not v6, goes on the stack of the other component and gets it
    ///    as its component. Then the held edges go back on the top in their initial sequence.
    /// 3. The count +1112 of the other component adds the count of `c`. With v6, the erase of v7 and v6 (slot 21 of
    ///    an edge, `DCM2_node::erase`) removes them from their lists, and the count decreases by 2.
    /// 4. If the split-off types (+1116) of the two components are different, the other component gets the type 2.
    ///
    /// Measured in step 87 of `c8_polygon`: a bond of three edges goes into the polygon of the partner, in the place
    /// of the partner.
    ///
    /// # Panics
    ///
    /// For a top edge of the type 1 with no partner (the original reads the address 96), and for an erased edge or
    /// component as the other component.
    pub fn merge(&mut self, c: ComponentId) {
        let (top, partner, other) = if self.components[c].kind == 1 {
            let Some(&top) = self.components[c].edges.last() else {
                return;
            };
            let partner = self.edges[top]
                .partner
                .expect("the top edge of a component of the type 1 is virtual (merge, 0x9b9770)");
            let Some(other) = self.edges[partner].component else {
                return;
            };
            (Some(top), Some(partner), other)
        } else {
            let Some(father) = self.components[c].father else {
                return;
            };
            assert!(
                !self.erased_edges.contains(&father),
                "the father edge of the merge is an erased edge (merge, 0x9b9770)"
            );
            let Some(other) = self.edges[father].component else {
                return;
            };
            (None, None, other)
        };
        assert!(
            self.component_list.contains(&other),
            "the merge goes into an erased component (merge, 0x9b9770)"
        );
        let mut held = Vec::new();
        while let Some(e) = self.components[other].edges.pop() {
            if Some(e) == partner {
                break;
            }
            held.push(e);
        }
        while let Some(e) = self.components[c].edges.pop() {
            if Some(e) != top {
                self.components[other].edges.push(e);
                self.edges[e].component = Some(other);
            }
        }
        while let Some(e) = held.pop() {
            self.components[other].edges.push(e);
        }
        self.components[other].added += self.components[c].added;
        if let (Some(top), Some(partner)) = (top, partner) {
            self.erase_edge(partner);
            self.erase_edge(top);
            self.components[other].added -= 2;
        }
        if self.components[other].split_off != self.components[c].split_off {
            self.components[other].split_off = 2;
        }
        self.component_list.retain(|&x| x != c);
    }

    /// `DCM2_node::erase` of an edge: the edge leaves its list (the list +4376 or the adjacency list of its start),
    /// and the port keeps its index in [`Self::erased_edges`]. O(n) in the lists.
    fn erase_edge(&mut self, e: EdgeId) {
        self.extra_edges.retain(|&x| x != e);
        let from = self.edges[e].from;
        self.vertices[from].adjacency.retain(|&x| x != e);
        self.erased_edges.insert(e);
    }

    /// The component (+96) of the virtual partner (+88) of the top edge of the component `c` of the type 1, or
    /// `None` for a component with no edge (decompiled lines 17 to 22 of `merge_components`, 0x9bf850). O(1).
    ///
    /// # Panics
    ///
    /// If the top edge has no partner: the original reads the address 96 then.
    #[must_use]
    pub fn partner_component(&self, c: ComponentId) -> Option<ComponentId> {
        let &top = self.components[c].edges.last()?;
        let partner = self.edges[top]
            .partner
            .expect("the top edge of a component of the type 1 is virtual (merge_components, 0x9bf850)");
        self.edges[partner].component
    }

    /// The test of a bond in `merge_components` (decompiled lines 43 to 64 of 0x9bf850): the component `c` has two
    /// edges of the type 0 with a bond (+56), or two edges of the type 0 with no bond. O(e) in the edges of `c`.
    #[must_use]
    pub fn two_of_a_kind(&self, c: ComponentId) -> bool {
        let (mut real, mut virtual_edges) = (0, 0);
        for &e in self.components[c].edges.iter().rev() {
            let edge = &self.edges[e];
            if edge.kind != 0 {
                continue;
            }
            let count = if edge.bond.is_some() {
                &mut real
            } else {
                &mut virtual_edges
            };
            *count += 1;
            if *count == 2 {
                return true;
            }
        }
        false
    }

    /// `DCM2_split_component::invalid_component()` (0x9be950): `true` for a component with no edge, or with no edge
    /// of the type 0 (+112) without a virtual partner (+88). O(e) in the edges of the component.
    ///
    /// The test of the top edge with a bond reads slot 12 and slot 13 of the node data (+120) of the partner. Slot 12
    /// of the plain node data (`offset_node`, 0x2813e0) gives null, thus that test does not act.
    #[must_use]
    pub fn invalid_component(&self, c: ComponentId) -> bool {
        !self.components[c]
            .edges
            .iter()
            .any(|&e| self.edges[e].kind == 0 && self.edges[e].partner.is_none())
    }

    /// The walk of `split_connected_component` (0x9c2310, decompiled lines 99 to 127) before `merge_components`:
    /// the father edge of each component of the type 0 becomes the end of the chain of copies (+104) from it. O(c)
    /// in the components and the copies.
    pub fn follow_copies(&mut self) {
        for c in 0..self.components.len() {
            if self.components[c].kind != 0 {
                continue;
            }
            let Some(mut e) = self.components[c].father else {
                continue;
            };
            while let Some(copy) = self.edges[e].copy {
                e = copy;
            }
            self.components[c].father = Some(e);
        }
    }

    /// `DCM2_split_component::dragged_parametric_point()` (0x9bea30) of the component `c`, with `point_drag` of
    /// [`Self::merge_components`]: `false` if the component has no edge, or if the first end of the top edge that is
    /// a point (the end +72, else the end +80) is not dragged. Else `regenerated` of the end +72, then of the end +80
    /// (`DCM2_g_node::a_regenerated_parametric(false)`, 0x7953c0). O(1) plus the two calls.
    pub(crate) fn dragged_parametric_point(
        &self,
        c: ComponentId,
        point_drag: impl Fn(Id<GNode>) -> Option<bool>,
        regenerated: impl Fn(Id<GNode>) -> bool,
    ) -> bool {
        let Some(&top) = self.components[c].edges.last() else {
            return false;
        };
        let Edge { from, to, .. } = self.edges[top];
        let (g2, g3) = (self.vertices[from].g, self.vertices[to].g);
        let dragged = point_drag(g2).unwrap_or_else(|| point_drag(g3) == Some(true));
        dragged && (regenerated(g2) || regenerated(g3))
    }

    /// The sequence of the walk of `split_connected_component` (0x9c2310, decompiled lines 130 thru 160) after
    /// `merge_components` if no call changes the component list: the components from the tail of the list, not the
    /// head. The tests use it. O(c).
    #[cfg(test)]
    #[must_use]
    pub fn split_off_order(&self) -> Vec<ComponentId> {
        self.component_list.iter().skip(1).rev().copied().collect()
    }
}

impl<F: Application> System<F> {
    /// The test of `DCM2_split_reducible` (0x9c2ea0) and its split functions for a node that the split uses as a
    /// fixed node: +140 is 1 or slot 94 gives `true`, and the type is not 27, and not 13 with slot 335 at 2 or 3. O(1).
    ///
    /// # Panics
    ///
    /// For the type 13 (slot 335, task B.4).
    pub fn split_fixed(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].fixed != FixedState::FROZEN && !self.unmovable(g) {
            return false;
        }
        match self.geometry(g).kind.0 {
            13 => panic!("slot 335 of the type 13 in DCM2_split (0x9c2ea0) comes with task B.4"),
            27 => false,
            _ => true,
        }
    }

    /// The active bonds of `g`: the first +16 bonds of the bond list (+168). O(n).
    pub(crate) fn split_active_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let active = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        let mut bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        bonds.truncate(active);
        bonds
    }

    /// The other bond (+64) of the bond `h` and its geometry node (`DCM2_h_node::graph_node`, the bond list +24 for
    /// a geometry that is not in a set). O(1).
    fn split_partner(&self, h: Id<Bond>) -> (Id<Bond>, Id<GNode>) {
        let pair = self.bonds[h]
            .pair
            .expect("a bond of a d node has the other bond of the d node (+64)");
        (pair, self.bonds[pair].g_node)
    }

    /// `propagate_down(h, a2)` (0x9b4da0): the bond `h` is a bond that the split walks. O(1).
    ///
    /// The d node must pass the tests of `split_walkable`. Then the result is `a2`, or with `a2` clear, the other
    /// bond is not passive (+52).
    pub fn split_propagate_down(&self, h: Id<Bond>, a2: bool) -> bool {
        let d = self.bonds[h].d_node;
        if !self.split_walkable(d) {
            return false;
        }
        a2 || !self.bonds[self.split_partner(h).0].passive
    }

    /// `DCM2_split::propagate_along(d, angles)` (0x9b81d0): the walk of a marker compute goes through `d`. O(1).
    ///
    /// The tests of [`Self::split_propagate_down`] for the d node, then with `angles` an angle (slot 204 with `false`,
    /// `slot_204_angle`: a star d node of a rigid star has its own function) gives `false`. Measured with `gdb` in `x2_comsol_polygon` (step 538): a PARALLEL gives 0
    /// for a marker with the byte +528 and 1 for a marker without it.
    ///
    /// With t nodes, slot 206 (`t_propagate_for_splitting`) takes the place of the type tests, as in
    /// `split_walkable`.
    ///
    /// # Panics
    ///
    /// Where [`Self::split_propagate_down`] panics.
    #[must_use]
    pub fn split_propagate_along(&self, d: Id<DNode>, angles: bool) -> bool {
        if !self.split_walkable(d) {
            return false;
        }
        !angles || !self.slot_204_angle(d)
    }

    /// The tests of `propagate_down` (0x9b4da0) and `propagate_along` (0x9b81d0) for the d node `d` with no t node.
    /// O(k) in the chain of `correct_non_rigid_bond`.
    ///
    /// 1. With the manager globals byte +19 ("use best code"): `correct_non_rigid_bond` (0x40b500,
    ///    [`Self::non_rigid_bond`]) and a d node with its two ends on one geometry give `false`.
    /// 2. Without the byte: the types 12, 25, and 66, and a shaping constraint (0x406250) with its two ends on one
    ///    geometry, give `false`.
    /// 3. Then slot 251 (`unresolvable_renormalised_bond`) and the bit 2 of +296 without a splitting equivalence give
    ///    `false`.
    ///
    /// With t nodes (`use_t_nodes` of the partition of `d`), slot 206 (`t_propagate_for_splitting`,
    /// [`Self::t_propagate_for_splitting`]) takes the place of the steps 1 and 2.
    fn split_walkable(&self, d: Id<DNode>) -> bool {
        let kind = self.d_nodes[d].kind.0;
        let [b1, b2] = self.d_nodes[d].bonds;
        let same_geometry = self.bonds[b1].g_node == self.bonds[b2].g_node;
        if self.use_t_nodes(self.partition_of_d(d)) {
            if !self.t_propagate_for_splitting(d) {
                return false;
            }
        } else if self.globals.use_best_code {
            // The byte +19: `correct_non_rigid_bond` (0x40b500), and a d node with its two ends on one geometry
            // (the g nodes of its first bond and of the pair of that bond), give `false`.
            if self.non_rigid_bond(d) || same_geometry {
                return false;
            }
        } else if matches!(kind, 12 | 25 | 66) || (Self::shaping_constraint(kind) && same_geometry) {
            return false;
        }
        // Slot 251 is `DCM2_d_node::unresolvable_renormalised_bond` (0x4005a0) in the vtables of `DCM2_d_node` and of
        // `DCM2_renormalise_d_node` (read in the relocations of the library): only a renormalised d node (slot 82)
        // with its two ends in one set asks slot 369 of the set.
        if self.unresolvable_renormalised_bond(d) {
            return false;
        }
        self.d_nodes[d].flags & 2 == 0 || self.splitting_equivalence(d)
    }

    /// `DCM2_d_node::shaping_constraint()` (0x406250): the types 49 to 54 and 56 to 59. O(1).
    #[must_use]
    pub const fn shaping_constraint(kind: i32) -> bool {
        matches!(kind, 49..=54 | 56..=59)
    }

    /// Slot 3 (`d_allowed`) of the split `kind`: `DCM2_split::d_allowed` (0x9b5cd0) for the object 1, and
    /// `DCM2_split_without_angles::d_allowed` (0x9b6bb0) for the objects 2 and 3. O(1).
    ///
    /// With no t node and the byte +19 clear: a non-rigid bond (`DCM2_d_node::non_rigid_bond`, 0x40b3b0) is permitted only if it is
    /// an internal d node of an equal derivative (`an_internal_equal_derivative`, 0x40b710). The object 1 permits
    /// each other d node. The objects 2 and 3 do not permit an angle (slot 204 with `false`, `slot_204_angle`). The
    /// call is virtual (vtable +1632): thus a star d node of a rigid star (`DCM2_rigid_star_d_node::angle`, 0x9cb970)
    /// is an angle when its star has only the angle component. Measured with `gdb` in the generated model
    /// `cad_348_30`: after `split_angular` of a line of a symmetry star, the walk of the object 2 does not go through
    /// the star of that line.
    ///
    /// With the byte +19 ("use best code"), no non-rigid bond (`correct_non_rigid_bond`, 0x40b500) is permitted, also
    /// not an internal d node of an equal derivative. The angle test of the objects 2 and 3 stays.
    ///
    /// With t nodes (`use_t_nodes` of the partition of `d`): the first bond of `d` must pass `propagate_down(h, true)`
    /// ([`Self::split_propagate_down`]). Then the object 1 (`translation_only` is 0, 0x9b4d90) permits the d node,
    /// and the objects 2 and 3 do not permit an angle.
    pub fn split_d_allowed(&self, kind: SplitKind, d: Id<DNode>) -> bool {
        if self.use_t_nodes(self.partition_of_d(d)) {
            return self.split_propagate_down(self.d_nodes[d].bonds[0], true)
                && (kind == SplitKind::WithAngles || !self.slot_204_angle(d));
        }
        if self.non_rigid_bond(d) && (self.globals.use_best_code || !self.an_internal_equal_derivative(d)) {
            return false;
        }
        kind == SplitKind::WithAngles || !self.slot_204_angle(d)
    }

    /// `DCM2_split::set_all_equivalent(g, v, a3)` (0x9ba490 and 0x9b7760): write the vertex `v` for `g` and for each
    /// geometry node that a splitting equivalence connects to `g`. The result is `true` if one of the nodes is fixed
    /// ([`Self::split_fixed`]). With `a3`, each node gets the flags of its equivalent node before the recursion
    /// ([`Self::split_copy_flags`]). `flags` is the flag object of the walk. O(n) in the class.
    ///
    /// For a set (the type bits 0x4000380), the bonds are the active bonds of each member, from the head of the
    /// member list (`split_bond_owners`). The partner of a bond is its graph node (`DCM2_h_node::graph_node`):
    /// the set of a member.
    ///
    /// # Panics
    ///
    /// For a set node with no member list (task B.5).
    pub fn split_set_all_equivalent(
        &self,
        s: &mut Split,
        flags: &mut SplitFlags,
        g: Id<GNode>,
        v: VertexId,
        a3: bool,
    ) -> bool {
        if s.vertex_of.get(&g) == Some(&v) {
            return false;
        }
        s.vertex_of.insert(g, v);
        let mut fixed = self.split_fixed(g);
        for owner in self.split_bond_owners(g, "set_all_equivalent of a set", 0x9b_7760) {
            for h in self.split_active_bonds(owner) {
                if !self.splitting_equivalence(self.bonds[h].d_node) {
                    continue;
                }
                let partner = self.split_graph_partner(h);
                if a3 {
                    self.split_copy_flags(s, flags, g, partner);
                }
                if s.vertex_of.get(&partner) != Some(&v) {
                    fixed |= self.split_set_all_equivalent(s, flags, partner, v, a3);
                }
            }
        }
        fixed
    }

    /// The nodes whose bonds the split walks for `g`: the members of a set (the type bits 0x4000380, slot 26 from the
    /// head), else `g`. O(m).
    ///
    /// # Panics
    ///
    /// With `what` for a set node with no member list (a relative transform node, task B.5).
    fn split_bond_owners(&self, g: Id<GNode>, what: &str, address: u32) -> Vec<Id<GNode>> {
        if self.geometry(g).type_bit & SET_TYPE_BITS == 0 {
            return vec![g];
        }
        if !self.is_app_set(g) {
            not_ported(what, address);
        }
        self.set_members(g)
    }

    /// The graph node of the other bond of `h` (`DCM2_h_node::graph_node(h +64)`, 0x61db60): the set of a member
    /// (`my_set`), else the node. O(1).
    fn split_graph_partner(&self, h: Id<Bond>) -> Id<GNode> {
        let (_, partner) = self.split_partner(h);
        self.my_set(partner).unwrap_or(partner)
    }

    /// `DCM2_split::create_fixed_tree(g, flags)` (0x9bb8d0): the two virtual vertices A and B of the fixed geometry
    /// `g`, then [`Self::split_create_tree`] from `g`. The result is A. The tree arcs are A → B → the vertex of `g`.
    /// O(n + e).
    pub fn split_create_fixed_tree(&self, s: &mut Split, g: Id<GNode>, flags: &mut SplitFlags) -> VertexId {
        let a = s.new_vertex(g);
        s.fake[0] = Some(a);
        let b = s.new_vertex(g);
        s.fake[1] = Some(b);
        let tree = self.split_create_tree(s, g, flags, None, 0);
        s.lowpts_on_tree_arc(b, tree);
        s.vertices[b].descendants += s.vertices[tree].descendants;
        let e = s.new_edge(b, tree, None);
        s.vertices[b].adjacency_count += 1;
        s.vertices[b].degree += 1;
        s.vertices[tree].father = Some(e);
        s.vertices[tree].degree += 1;
        s.lowpts_on_tree_arc(a, b);
        s.vertices[a].descendants += s.vertices[b].descendants;
        let e = s.new_edge(a, b, None);
        s.vertices[a].degree += 1;
        s.vertices[a].adjacency_count += 1;
        s.vertices[b].degree += 1;
        s.vertices[b].father = Some(e);
        a
    }

    /// A frond from the new vertex `v` to the virtual vertex `w` in `create_tree` (0x9ba830, decompiled lines 129 to
    /// 180). O(1).
    fn split_virtual_frond(s: &mut Split, v: VertexId, w: VertexId) {
        s.new_edge(v, w, None);
        s.vertices[w].degree += 1;
        s.vertices[v].adjacency_count += 1;
        s.vertices[v].degree += 1;
        s.lowpts_on_frond(v, w);
    }

    /// `DCM2_split::create_tree(g, flags, from)` (0x9ba830): the depth-first walk that makes the vertices and the
    /// edges from `g`. `from` is the bond that the walk comes through. `depth` is the number of levels before this
    /// call. The result is the vertex of `g`. O(n + e) for the full walk.
    ///
    /// 1. `g` gets the flag. A node with no vertex gets a new vertex and [`Self::split_set_all_equivalent`]. A class
    ///    with a fixed node gets a frond to the virtual vertex A, and also to B if the walk comes through a bond.
    /// 2. For each active bond of `g` from the head that [`Self::split_propagate_down`] permits: a splitting
    ///    equivalence goes into its node if that node has no flag. Else a permitted d node (slot 3) to a different
    ///    vertex adds 1 to the degree. The bond `from` stops there. A partner with no vertex becomes a child with a
    ///    tree arc. A partner with a number that is not more than the number of `g` gets a frond. Before the degree,
    ///    a bond of `split_dependee_bond` goes on the stack of the parametric dependees.
    /// 3. Each bond of that stack from the top, with a node of its first bond (+120) that is not `g`, gets
    ///    `split_connect_parametric_dependees` (0x9bbe40).
    /// 4. `connect_offset_tree` (0x9ba580) for an offset node and for a node with offsets: the vertices of the other
    ///    nodes of the offset tree get a tree arc or a fake frond of the type 2.
    ///    `connect_equation_variables` (0x9bb0e0) does nothing in the port: it has no active equation variable (g
    ///    +344).
    ///
    /// For a set, the steps 2 thru 4 run for each member, from the head of the member list, and the partner of a bond
    /// is its graph node (the set of a member).
    ///
    /// # Panics
    ///
    /// When the recursion budget of the system (+2672) becomes negative, for a set node with no member list, and for a
    /// set member with an offset tree. These come with task B.5.
    pub fn split_create_tree(
        &self,
        s: &mut Split,
        g: Id<GNode>,
        flags: &mut SplitFlags,
        from: Option<Id<Bond>>,
        depth: i32,
    ) -> VertexId {
        self.split_create_tree_from(s, g, flags, from.map_or(TreeFrom::Root, TreeFrom::Bond), depth)
    }

    /// [`Self::split_create_tree`] with the argument `from` of the original, which can also be the fake pointer 1 of
    /// [`Self::split_connect_offset_tree`]. O(n + e) for the full walk.
    fn split_create_tree_from(
        &self,
        s: &mut Split,
        g: Id<GNode>,
        flags: &mut SplitFlags,
        from: TreeFrom,
        depth: i32,
    ) -> VertexId {
        let through_bond = from != TreeFrom::Root;
        let from = match from {
            TreeFrom::Bond(h) => Some(h),
            TreeFrom::Root | TreeFrom::Offset => None,
        };
        flags.push(g);
        let v = if let Some(&v) = s.vertex_of.get(&g) {
            v
        } else {
            let v = s.new_vertex(g);
            let blocking = s.blocking(v);
            if self.split_set_all_equivalent(s, flags, g, v, blocking && through_bond)
                && !s.blocking(v)
                && let Some(a) = s.fake[0]
            {
                Self::split_virtual_frond(s, v, a);
                if through_bond {
                    let b = s.fake[1].expect("the virtual vertex B (+4408) with A (+4400)");
                    Self::split_virtual_frond(s, v, b);
                    if s.blocking(b) {
                        s.vertices[v].lowpt1 = b;
                    }
                }
            }
            v
        };
        if s.blocking(v) {
            return v;
        }
        assert!(
            RECURSION_BUDGET - (depth + 1) * LEVEL_COST >= 0,
            "the stop of DCM2_split::create_tree (0x9ba830) at the recursion budget comes with task B.5"
        );
        // The stack of the parametric dependees (+4424). The lock of the original makes the part of this level a
        // separate stack, thus a local vector is equivalent. For a set, each member in its turn gives the bonds, the
        // dependees, and the offset tree (the loop at LABEL_19).
        for owner in self.split_bond_owners(g, "create_tree of a set", 0x9b_a830) {
            let mut dependees = Vec::new();
            for h in self.split_active_bonds(owner) {
                if !self.split_propagate_down(h, false) {
                    continue;
                }
                let d = self.bonds[h].d_node;
                let (pair, _) = self.split_partner(h);
                let partner = self.split_graph_partner(h);
                if self.splitting_equivalence(d) {
                    if !flags.contains(partner) {
                        self.split_create_tree(s, partner, flags, Some(pair), depth + 1);
                    }
                    continue;
                }
                let target = s.vertex_of.get(&partner).copied();
                if !self.split_d_allowed(s.kind, d) || target == Some(v) {
                    continue;
                }
                if self.split_dependee_bond(h) {
                    dependees.push(h);
                }
                s.vertices[v].degree += 1;
                if Some(h) == from {
                    continue;
                }
                match target {
                    None => {
                        let child = self.split_create_tree(s, partner, flags, Some(pair), depth + 1);
                        s.vertices[v].descendants += s.vertices[child].descendants;
                        s.lowpts_on_tree_arc(v, child);
                        let e = s.new_edge(v, child, Some(h));
                        s.vertices[v].adjacency_count += 1;
                        s.vertices[child].father = Some(e);
                    }
                    Some(w) if s.blocking(w) || s.number(w) <= s.number(v) => {
                        s.lowpts_on_frond(v, w);
                        s.new_edge(v, w, Some(h));
                        s.vertices[v].adjacency_count += 1;
                    }
                    Some(_) => {}
                }
            }
            while let Some(h) = dependees.pop() {
                let d = self.bonds[h].d_node;
                // The type 15 and 24 bonds on the stack are on the dependee. A shaping constraint gives the node of
                // its first bond (+120).
                let dependent = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                if dependent != g {
                    self.split_connect_parametric_dependees(s, g, dependent, flags, depth);
                }
            }
            if owner != g && (self.g_nodes[owner].offset_parent.is_some() || !self.g_nodes[owner].offsets.is_empty()) {
                not_ported("connect_offset_tree of a set member", 0x9b_a580);
            }
            self.split_connect_offset_tree(s, owner, v, flags, depth);
        }
        v
    }

    /// `DCM2_split::connect_offset_tree(g, flags)` (0x9ba580): connect the vertex `v` of `g` to the vertices of the
    /// other nodes of its offset tree. An offset node and a node with offsets act. Each other node does nothing.
    /// O(t·(n + e)) for the t nodes of the tree, with the walks of `create_tree`.
    ///
    /// The nodes come from the stack of `gather_offset_tree(root, stack, false, false)` (0x76aa90) from its top: the
    /// root of the tree (slot 13 of the node data, `offset_base`), then the offsets in the pre-order of
    /// [`Self::offset_tree`]. An offset node with the internal status 11 is not on the stack. For each node w
    /// (`DCM2_g_node::graph_node` is the node, because the port has no set):
    ///
    /// - A node with no vertex: the degree of `v` (+120) increases by 1, and `create_tree(w, flags, 1)` makes its
    ///   vertex c (the fake pointer 1 is a bond for the virtual fronds, but no bond of the walk is equal to it). Then
    ///   `v` gets the descendants of c and the low points of the tree arc (slot 5), and a new edge v → c of the type 2
    ///   with no bond goes to the head of the list of `v` (+136). The adjacency count of `v` (+128) and the degree of
    ///   c increase by 1, and c gets the edge as its father (+112).
    /// - A node with a vertex c that is not `v`: if no edge of the list of `v` goes to c, and no edge of the list of c
    ///   goes to `v`, `make_fake_frond` of the type 2 from the vertex with the larger number (+64, `v` for equal
    ///   numbers) to the other.
    fn split_connect_offset_tree(&self, s: &mut Split, g: Id<GNode>, v: VertexId, flags: &mut SplitFlags, depth: i32) {
        if self.g_nodes[g].offset_parent.is_none() && self.g_nodes[g].offsets.is_empty() {
            return;
        }
        let root = self.offset_root(g);
        let nodes: Vec<Id<GNode>> = std::iter::once(root)
            .chain(self.offset_tree(root).into_iter().filter(|&o| self.s_status(o) != 11))
            .collect();
        for w in nodes {
            match s.vertex_of.get(&w).copied() {
                None => {
                    s.vertices[v].degree += 1;
                    let c = self.split_create_tree_from(s, w, flags, TreeFrom::Offset, depth + 1);
                    s.vertices[v].descendants += s.vertices[c].descendants;
                    s.lowpts_on_tree_arc(v, c);
                    let e = s.new_edge(v, c, None);
                    s.edges[e].kind = 2;
                    s.vertices[v].adjacency_count += 1;
                    s.vertices[c].degree += 1;
                    s.vertices[c].father = Some(e);
                }
                Some(c) if c != v => {
                    let joins = |a: VertexId, b: VertexId| s.vertices[a].adjacency.iter().any(|&e| s.edges[e].to == b);
                    if !joins(v, c) && !joins(c, v) {
                        if s.number(v) >= s.number(c) {
                            s.make_fake_frond(v, c, 2);
                        } else {
                            s.make_fake_frond(c, v, 2);
                        }
                    }
                }
                Some(_) => {}
            }
        }
    }

    /// `DCM2_split::connect_parametric_dependees(g, dependent, flags)` (0x9bbe40): connect the vertex of `g` to the
    /// other dependees of `dependent`. `depth` is the level of the `create_tree` of `g`. O(b) in the bonds of
    /// `dependent`, plus the walks of [`Self::split_connect`].
    ///
    /// For each active bond `h` of `dependent` from the head that [`Self::split_propagate_down`] permits:
    ///
    /// - A bond of the type 15 or 24 on the dependent (`DCM2_d_node::dependent`, 0x795270) gives the dependee
    ///   (`DCM2_d_node::dependee`, 0x7952b0).
    /// - A shaping constraint gives the node of the other bond (+64).
    /// - Each other bond gives nothing: slot 223 (`ted_star_d_node`) is null, because the port makes no ted star.
    ///
    /// A node that is not `dependent` gets [`Self::split_connect`]. A `false` result stops the walk.
    fn split_connect_parametric_dependees(
        &self,
        s: &mut Split,
        g: Id<GNode>,
        dependent: Id<GNode>,
        flags: &mut SplitFlags,
        depth: i32,
    ) {
        let (mut count, mut found) = (0, false);
        for h in self.split_active_bonds(dependent) {
            if !self.split_propagate_down(h, false) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind.0;
            let other = if matches!(kind, 15 | 24) {
                if self.bonds[h].g_node != self.bonds[self.d_nodes[d].bonds[0]].g_node {
                    continue;
                }
                self.bonds[self.d_nodes[d].bonds[1]].g_node
            } else if Self::shaping_constraint(kind) {
                self.split_partner(h).1
            } else {
                continue;
            };
            if other != dependent && !self.split_connect(s, g, other, h, (&mut count, &mut found), flags, depth) {
                return;
            }
        }
    }

    /// `DCM2_split::connect(g, other, h, count, found, flags)` (0x9bbc10): an edge of the type 1 with no bond between
    /// the vertex of `g` and the vertex of `other`. `state` holds the count of the calls and the flag that `g` was one
    /// of the first two nodes. O(a) in the adjacency lists, plus the walk of `create_tree`.
    ///
    /// 1. After two calls, the result is `false` if no call had `other` equal to `g`.
    /// 2. An `other` with no vertex gets `create_tree` from `h`, and a tree arc of the type 1 from the vertex of `g`.
    /// 3. An `other` with a different vertex and no edge between the two vertices gets `make_fake_frond` (0x9ba4b0)
    ///    of the type 1, from the vertex with the higher number (or the same number).
    ///
    /// The node of the tests and of the vertex is `DCM2_g_node::graph_node(other)` (0x5e52e0): the set of a set
    /// member, else `other`.
    #[allow(clippy::too_many_arguments)]
    fn split_connect(
        &self,
        s: &mut Split,
        g: Id<GNode>,
        other: Id<GNode>,
        h: Id<Bond>,
        state: (&mut i32, &mut bool),
        flags: &mut SplitFlags,
        depth: i32,
    ) -> bool {
        let (count, found) = state;
        let other = self.my_set(other).unwrap_or(other);
        if g == other {
            if *count <= 1 {
                *found = true;
            } else if !*found {
                return false;
            }
        } else if !*found && *count > 1 {
            return false;
        }
        let v = *s
            .vertex_of
            .get(&g)
            .expect("the node of create_tree has its vertex (+280)");
        *count += 1;
        match s.vertex_of.get(&other).copied() {
            None => {
                s.vertices[v].degree += 1;
                let child = self.split_create_tree(s, other, flags, Some(h), depth + 1);
                s.vertices[v].descendants += s.vertices[child].descendants;
                s.lowpts_on_tree_arc(v, child);
                let e = s.new_edge(v, child, None);
                s.edges[e].kind = 1;
                s.vertices[v].adjacency_count += 1;
                s.vertices[child].degree += 1;
                s.vertices[child].father = Some(e);
            }
            Some(w) if w != v => {
                let joined = |a: VertexId, b: VertexId| s.vertices[a].adjacency.iter().any(|&e| s.edges[e].to == b);
                if !joined(v, w) && !joined(w, v) {
                    if s.number(v) >= s.number(w) {
                        s.make_fake_frond(v, w, 1);
                    } else {
                        s.make_fake_frond(w, v, 1);
                    }
                }
            }
            Some(_) => {}
        }
        true
    }

    /// `DCM2_split::split_connected_component(g, flags)` (slot 1, 0x9c2310) of the objects 1 and 2: the split of the
    /// connected component of `g`. The line set object calls this function for each class with the slots of the line
    /// set object (`split_line_set.rs`). O(n + e).
    ///
    /// 1. A node that the split uses as a fixed node ([`Self::split_fixed`]) gets `create_fixed_tree`. A node with a type
    ///    bit of 0xA703800 gives nothing. Each other node gets `create_tree`.
    /// 2. If the recursion budget did not stop the split: slot 7, slot 8 from the root, slot 4 on each vertex from
    ///    the tail of the vertex list (the objects 1 and 2 give `false`), and `split_the_tree` with an empty ESTACK.
    /// 3. A component of the type 0 with a father edge goes along the chain of copies (+104) to its end
    ///    ([`Split::follow_copies`]). Then `merge_components`, and `split_off_one_point` (0x9c16c0) or
    ///    `split_off_two_point` (0x9c1cf0) on each component from the tail that is not the head.
    /// 4. `reset`.
    ///
    /// # Panics
    ///
    /// Where the functions of the split panic.
    pub fn split_connected_component(&mut self, s: &mut Split, g: Id<GNode>, flags: &mut SplitFlags) {
        let tree = if self.split_fixed(g) {
            self.split_create_fixed_tree(s, g, flags)
        } else if self.geometry(g).type_bit & NOT_GEOMETRY_BITS != 0 {
            return;
        } else {
            self.split_create_tree(s, g, flags, None, 0)
        };
        if !s.stopped {
            s.order_adjacency_vectors();
            s.explore_the_tree(tree);
            for &v in s.vertex_list.iter().rev() {
                // The original calls slot 4 and ignores the result.
                let _ = s.blocking(v);
            }
            s.edge_stack.clear();
            s.split_the_tree(tree);
            s.edge_stack.clear();
            s.follow_copies();
            let t_nodes = self.use_t_nodes(self.partition_of(g));
            let translation = s.kind != SplitKind::WithAngles;
            let splittable = |split: &Split, c: ComponentId| {
                if split.components[c].kind == 0 {
                    self.split_one_point_splittable(split, c, translation)
                } else {
                    self.split_two_point_splittable(split, c, translation)
                }
            };
            s.merge_components(
                |g| (self.geometry(g).kind.0 == 0).then(|| self.drag_status(g) != 0),
                |g| self.a_regenerated_parametric(g, false),
                t_nodes.then_some(&splittable as TSplittable<'_>),
            );
            self.split_off_components(s, flags);
        }
        s.reset();
    }

    /// The part of `DCM2_split_reducible` (0x9c2ea0) after its entry test: the three split objects. The result is
    /// `true` if the split changes the plan. O(n·(n + e)) in the nodes and the bonds.
    ///
    /// The three objects use one marker stack (v324, the top last). Each object ends with
    /// `end_split_object`: the split children of its list "g_new" go to `unresolved_list`, and the flags of
    /// the three lists go. Measured with `gdb` in `c8_over_defined`, `c8_over_defined_rectangle`, `c8_rectangle`,
    /// and `c8_polygon`.
    ///
    /// 1. The object 1 (`DCM2_split_with_angles`): `split_walk_fixed_and_free`. Each marker gives a seed
    ///    (slot 372): a node and its renormalised d node. The first marker is the top of the seed stack (v328).
    /// 2. The object 2 (`DCM2_split_without_angles`): each seed from the top, in the sequence of the markers. The first
    ///    seed starts at the first fixed node of `unresolved_list` if there is one. The two bonds of the d node of
    ///    the seed go to the heads of their lists first. Then `split_walk_fixed_and_free`.
    /// 3. Slot 369 (`verify`) with no list on each marker of the object 2, from the top. A marker that fails gets
    ///    slot 371 (`unsplit_and_erase`). The test of the manager globals dword +132 writes the abort flag only for a
    ///    forced abort, which the port does not have. A user abort (option 10040) undoes all markers and gives
    ///    `false`.
    /// 4. Slot 370 (`verify_double_bond`) on each marker from the top: 1 adds a seed, 2 undoes the split.
    /// 5. The object 3 (`DCM2_split_line_set`): each seed from the top of the seed stack (the new seeds, then the
    ///    seeds of the object 1), with the bonds of its d node at the heads. Then its walks of the fixed nodes and the
    ///    nodes with no flag. All flags go.
    /// 6. Slot 369 with the unknown list on each marker from the top. A `true` result makes the result `true`. A
    ///    marker that fails gets slot 371.
    /// 7. With a `true` result, the nodes of `unresolved_list` that `mark_resolved` resolves go to the unknown list
    ///    ([`Self::split_move_resolved`]).
    ///
    /// # Panics
    ///
    /// Where the splits and the tests of the markers panic.
    pub fn split_reducible_run(&mut self, p: Id<Partition>) -> bool {
        let unresolved = self.partitions[p].unresolved;
        let mut flags = SplitFlags::default();
        // Object 1. Its seeds go on the stack v328 (the top last): the first marker is the top.
        let mut s = self.new_split_object(p, SplitKind::WithAngles, Vec::new());
        self.split_walk_fixed_and_free(&mut s, &mut flags);
        let mut markers = self.end_split_object(&mut s, &mut flags);
        let count = markers.len();
        let mut seeds: Vec<(Id<GNode>, Option<Id<DNode>>)> =
            markers.iter().rev().map(|&m| self.split_seed(m)).collect();
        // Object 2: the seeds from the top, then the fixed nodes and the nodes with no flag.
        let mut s = self.new_split_object(p, SplitKind::WithoutAngles, markers);
        for (i, &(seed, d)) in seeds.iter().rev().enumerate() {
            let fixed = nodes_of(&self.g_nodes, &self.g_lists, unresolved)
                .into_iter()
                .find(|&g| self.split_fixed(g));
            let start = if i == 0 { fixed.unwrap_or(seed) } else { seed };
            self.split_bonds_to_head(d);
            self.split_connected_component(&mut s, start, &mut flags);
        }
        self.split_walk_fixed_and_free(&mut s, &mut flags);
        markers = self.end_split_object(&mut s, &mut flags);
        // The test of the markers of the object 2, from the top. A marker that passes keeps its place.
        let (mut set1, mut set2) = (Vec::new(), Vec::new());
        let mut kept = Vec::new();
        while markers.len() > count {
            let m = markers.pop().expect("a marker of the object 2");
            if self.verify_marker(p, m, None, Some((&mut set1, &mut set2))) {
                kept.push(m);
            } else {
                self.unsplit_and_erase(m);
            }
        }
        markers.extend(kept.into_iter().rev());
        if self.user_abort(false) {
            while let Some(m) = markers.pop() {
                self.unsplit_and_erase(m);
            }
            return false;
        }
        // Slot 370 (`verify_double_bond`) on each marker from the top: 1 keeps the marker and gives a seed to the
        // object 3, 2 undoes the split, and 0 keeps the marker.
        let mut kept = Vec::new();
        while let Some(m) = markers.pop() {
            match self.verify_double_bond_in(p, m) {
                1 => {
                    kept.push(m);
                    seeds.push(self.split_seed(m));
                }
                2 => self.unsplit_and_erase(m),
                _ => kept.push(m),
            }
        }
        markers.extend(kept.into_iter().rev());
        // Object 3: each seed from the top, then the fixed nodes and the nodes with no flag.
        let mut s = self.new_split_object(p, SplitKind::LineSet, markers);
        while let Some((seed, d)) = seeds.pop() {
            self.split_bonds_to_head(d);
            self.split_line_set_component(&mut s, seed, &mut flags);
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, unresolved) {
            if !flags.contains(g) && self.split_fixed(g) {
                self.split_line_set_component(&mut s, g, &mut flags);
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, unresolved) {
            if !flags.contains(g) {
                self.split_line_set_component(&mut s, g, &mut flags);
            }
        }
        markers = self.end_split_object(&mut s, &mut flags);
        flags.stack.clear();
        // The last test of each marker from the top, with the unknown list.
        let unknown = self.partitions[p].unknown;
        let mut result = false;
        while let Some(m) = markers.pop() {
            if self.verify_marker(p, m, Some(unknown), None) {
                result = true;
            } else {
                self.unsplit_and_erase(m);
            }
        }
        if result {
            self.split_move_resolved(p);
        }
        result
    }

    /// A split object of the kind `kind` for `DCM2_split_reducible` (0x9c2ea0) in the partition `p`: the constructor
    /// (0x9ba110) with its list "g_new" (+88) and the marker stack of the caller (+80). O(1).
    fn new_split_object(&mut self, p: Id<Partition>, kind: SplitKind, markers: Vec<Id<GNode>>) -> Split {
        let mut s = Split::new(kind);
        // `DCM2_ds_g_node_list(system, "g_new")`: the list belongs to the system of the partition.
        let g_new = self.g_lists.insert(crate::model::list::NodeList::new());
        self.owner.insert(g_new, p);
        s.g_new = Some(g_new);
        s.markers = markers;
        s.partition = Some(p);
        s
    }

    /// The loops of the objects 1 and 2 of `DCM2_split_reducible` (0x9c2ea0): `split_connected_component` on each
    /// fixed node of `unresolved_list` with no flag, from the head, then on each node with no flag. The second loop
    /// is the inline copy of `split_connected_component` at 0x9c3397 (object 1) and 0x9c3d4f (object 2), which has
    /// the same steps. O(n·(n + e)).
    fn split_walk_fixed_and_free(&mut self, s: &mut Split, flags: &mut SplitFlags) {
        let p = s.partition.expect("the split object has its partition");
        let unresolved = self.partitions[p].unresolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unresolved) {
            if !flags.contains(g) && self.split_fixed(g) {
                self.split_connected_component(s, g, flags);
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, unresolved) {
            if !flags.contains(g) {
                self.split_connected_component(s, g, flags);
            }
        }
    }

    /// The end of each object of `DCM2_split_reducible` (0x9c2ea0, decompiled lines 977 to 984): slot 20
    /// (`move_to_list(unresolved, null)`) on the head of "g_new" until it is empty, then `reset_flags` of the three
    /// lists. The result is the marker stack. O(n).
    fn end_split_object(&mut self, s: &mut Split, flags: &mut SplitFlags) -> Vec<Id<GNode>> {
        let p = s.partition.expect("the split object has its partition");
        let unresolved = self.partitions[p].unresolved;
        let g_new = s.g_new.take().expect("the split object has its list g_new");
        while let Some(g) = self.g_lists[g_new].head() {
            crate::model::list::move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unresolved), None);
        }
        self.owner.remove(&g_new);
        self.g_lists.remove(g_new);
        self.split_reset_flags(p, flags);
        std::mem::take(&mut s.markers)
    }

    /// The seed of a marker for the next object: slot 372 (`get_split_g_node`) gives the node and the renormalised d
    /// node. A one-point marker gives no d node (measured in `c8_over_defined_rectangle`: the child). O(1).
    ///
    /// # Panics
    ///
    /// For a marker with no split node: the original then starts a walk at null.
    fn split_seed(&self, marker: Id<GNode>) -> (Id<GNode>, Option<Id<DNode>>) {
        let (g, d) = self.split_g_node(marker);
        (
            g.expect("a marker of DCM2_split_reducible has a split node (slot 372)"),
            d,
        )
    }

    /// `DCM2_node::move_to_head` on the first bond (+120) of the seed d node, then on its other bond (+64), before the
    /// walk from a seed (decompiled lines 1137 to 1139 and 2098 to 2100). O(1).
    ///
    /// # Panics
    ///
    /// If the d node is erased: the original then reads the memory of an erased node.
    pub(crate) fn split_bonds_to_head(&mut self, d: Option<Id<DNode>>) {
        let Some(d) = d else {
            return;
        };
        assert!(
            self.d_nodes.contains(d),
            "the seed of an erased marker in DCM2_split_reducible (0x9c2ea0) comes with task B.5"
        );
        for h in self.d_nodes[d].bonds {
            crate::model::list::move_to_head(&mut self.bonds, &mut self.bond_lists, h);
        }
    }

    /// `DCM2_split_flagged_g_nodes::reset_flags(list)` (0x9b7d20) on the unresolved, unknown, and unresolvable
    /// lists: the nodes of the list lose the flag. The other nodes keep it, and each call reverses their sequence on
    /// the stack. O(n·m).
    pub fn split_reset_flags(&self, p: Id<Partition>, flags: &mut SplitFlags) {
        let partition = &self.partitions[p];
        let lists = [
            Some(partition.unresolved),
            Some(partition.unknown),
            partition.plan.unresolvable,
        ];
        for list in lists {
            let nodes = list.map(|l| nodes_of(&self.g_nodes, &self.g_lists, l));
            let nodes = nodes.unwrap_or_default();
            flags.stack.retain(|g| !nodes.contains(g));
            flags.stack.reverse();
        }
    }

    /// `DCM2_split_line_set::split_connected_component(g, flags)` (slot 1 of the object 3, 0x9c25e0): the split of
    /// the sets of parallel lines in the component of `g`. O(n + e).
    ///
    /// 1. A node with no active bond gets the flag and nothing more. A line starts at the partner of its first
    ///    permitted bond, if that partner is not a line. A line with no permitted bond gets the flag.
    /// 2. `get_max_line_set` gives m, the highest absolute parallel class (+148) of the lines. With m = 0 the
    ///    function stops.
    /// 3. `record_line_sets` counts the lines of each class from −m to m, and keeps the nodes that are not lines and
    ///    the fixed nodes. With no node that is not a line, the function stops.
    /// 4. The start nodes: the nodes that are not lines, then the start node if it is not on the top, then the fixed
    ///    nodes from the top of their stack. Then each class with two lines or more gets the split of
    ///    `DCM2_split::split_connected_component` with the functions of the line set object
    ///    ([`Self::split_line_set_classes`]).
    ///
    /// # Panics
    ///
    /// Where the walks panic.
    pub fn split_line_set_component(&mut self, s: &mut Split, g: Id<GNode>, flags: &mut SplitFlags) {
        let bonds = self.split_active_bonds(g);
        if bonds.is_empty() {
            flags.push(g);
            return;
        }
        let mut start = g;
        if self.geometry(g).kind.0 == LINE {
            let first = bonds
                .iter()
                .copied()
                .find(|&h| self.split_d_allowed(s.kind, self.bonds[h].d_node));
            let Some(h) = first else {
                flags.push(g);
                return;
            };
            // `DCM2_h_node::graph_node` (0x61db60) of the other bond: the set of a member.
            let partner = self.split_graph_partner(h);
            if self.geometry(partner).kind.0 != LINE {
                start = partner;
            }
        }
        let mut walk = LineSetWalk::default();
        let max = self.split_get_max_line_set(s, start, &mut walk, flags, 0);
        if max == 0 {
            return;
        }
        let mut counts = vec![0; usize::try_from(2 * max + 1).expect("a class that is not negative")];
        let mut others = Vec::new();
        let mut fixed = Vec::new();
        // The two walks use the same `DCM2_flagged_nodes` (v68 of the original), thus the d flags of the first walk
        // stay for the second walk.
        self.split_record_line_sets(s, start, max, &mut counts, &mut others, &mut fixed, &mut walk);
        if others.is_empty() {
            return;
        }
        if others.last() != Some(&start) {
            others.push(start);
        }
        while let Some(f) = fixed.pop() {
            others.push(f);
        }
        self.split_line_set_classes(s, &others, &counts, max, flags);
    }

    /// `DCM2_split_line_set::get_max_line_set(g, path, flags)` (0x9b8390): the highest absolute parallel class
    /// (+148) of the lines that the walk from `g` gets to. Each node of the walk gets the flag of `flags`. O(n + e).
    ///
    /// # Panics
    ///
    /// When the recursion budget (+2672, 80 for each level) becomes negative (task B.5).
    pub fn split_get_max_line_set(
        &self,
        s: &Split,
        g: Id<GNode>,
        walk: &mut LineSetWalk,
        flags: &mut SplitFlags,
        depth: i32,
    ) -> i32 {
        assert!(
            RECURSION_BUDGET - (depth + 1) * LINE_SET_LEVEL_COST >= 0,
            "the stop of get_max_line_set (0x9b8390) at the recursion budget comes with task B.5"
        );
        walk.path.push(g);
        flags.push(g);
        let mut max = if self.geometry(g).kind.0 == LINE {
            self.g_nodes[g].classes[0].abs()
        } else {
            0
        };
        // The walk tests each bond at the time of its visit: a deeper level can change the path and the d flags. A set
        // walks the bonds of its members (slot 26, from the head).
        for owner in self.split_bond_owners(g, "get_max_line_set of a set", 0x9b_8390) {
            for h in self.split_active_bonds(owner) {
                if let Some(partner) = self.split_next_partner(s, h, walk) {
                    max = max.max(self.split_get_max_line_set(s, partner, walk, flags, depth + 1));
                }
            }
        }
        walk.path.pop();
        max
    }

    /// The test of one bond `h` of the walks of the line set object (see [`Self::split_line_set_bonds`]): the partner
    /// to visit, or `None`. The partner is the graph node of the other bond (`DCM2_h_node::graph_node`, 0x61db60): the
    /// set of a member. The test toggles the flag of the d node. O(n) for the path.
    fn split_next_partner(&self, s: &Split, h: Id<Bond>, walk: &mut LineSetWalk) -> Option<Id<GNode>> {
        let partner = self.split_graph_partner(h);
        let d = self.bonds[h].d_node;
        if self.s_status(partner) == 11 || !self.split_d_allowed(s.kind, d) {
            return None;
        }
        let second = !walk.visited.insert(d);
        if second {
            walk.visited.remove(&d);
            return None;
        }
        (!walk.path.contains(&partner)).then_some(partner)
    }

    /// `DCM2_split_line_set::record_line_sets(g, counts, m, others, fixed, path)` (0x9b8dd0): the walk from `g` adds
    /// 1 to the count of the parallel class of each line (the index is the class plus `m`). It puts each fixed node
    /// on `fixed` and each node that is not a line on `others`, in the sequence of the finish. O(n + e).
    #[allow(clippy::too_many_arguments)]
    pub fn split_record_line_sets(
        &self,
        s: &Split,
        g: Id<GNode>,
        max: i32,
        counts: &mut [i32],
        others: &mut Vec<Id<GNode>>,
        fixed: &mut Vec<Id<GNode>>,
        walk: &mut LineSetWalk,
    ) {
        walk.path.push(g);
        // A set walks the bonds of its members (slot 26, from the head).
        for owner in self.split_bond_owners(g, "record_line_sets of a set", 0x9b_8dd0) {
            for h in self.split_active_bonds(owner) {
                if let Some(partner) = self.split_next_partner(s, h, walk) {
                    self.split_record_line_sets(s, partner, max, counts, others, fixed, walk);
                }
            }
        }
        if self.split_fixed(g) {
            fixed.push(g);
        }
        if self.geometry(g).kind.0 == LINE {
            let index = usize::try_from(self.g_nodes[g].classes[0] + max).expect("a class between −m and m");
            counts[index] += 1;
        } else {
            others.push(g);
        }
        walk.path.pop();
    }

    /// The test of `create_tree` (0x9ba830, decompiled lines 332 to 349) that puts the bond `h` on the stack of the
    /// parametric dependees. For the types 15 and 24, the node of `h` must be the dependee (`DCM2_d_node::dependee`,
    /// 0x7952b0: the node of the second bond). Else a shaping constraint, or slot 223 (`ted_star_d_node`) with a
    /// partner of the types 4 to 6. Slot 223 is null, because the port makes no ted star. O(1).
    fn split_dependee_bond(&self, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let kind = self.d_nodes[d].kind.0;
        if matches!(kind, 15 | 24) {
            return self.bonds[h].g_node == self.bonds[self.d_nodes[d].bonds[1]].g_node;
        }
        Self::shaping_constraint(kind)
    }
}

#[cfg(test)]
mod tests {
    use super::{ComponentId, Edge, Split, SplitFlags, SplitKind};
    use crate::model::arena::{Arena, Id};
    use crate::model::list::{move_to_list, nodes_of};
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The model of `o4_tangent_circles` after `evaluate_prepare`: the fixed line 1, the circles 2 and 3 with radii,
    /// and the fixed point 4 concentric with the circle 2. The bonds of the circle 3 are passive, as they are
    /// after the resolve stage, before the split. The result has the nodes 1 to 4.
    pub(crate) fn tangent_circles() -> (System<TestApp>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Circle([0.0, 1.2], 1.0)),
            (3, Shape::Circle([3.0, 2.5], 2.0)),
            (4, Shape::Point([0.0, 1.0])),
        ]);
        let dims = [
            (10, DType::Tangent, 2, 1),
            (12, DType::Tangent, 3, 1),
            (13, DType::Tangent, 2, 3),
            (15, DType::Concentric, 4, 2),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, _, _)| (a, (t, 0.0))));
        app.dimensions
            .extend([(11, (DType::Radius, 1.0)), (14, (DType::Radius, 2.0))]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                .expect("a dimension");
        }
        s.add_r(AppPtr::from_addr(11), g[1]).expect("a radius");
        s.add_r(AppPtr::from_addr(14), g[2]).expect("a radius");
        s.fix(g[0]);
        s.fix(g[3]);
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        s.passify_all_active(g[2]);
        (s, [g[0], g[1], g[2], g[3]])
    }

    #[test]
    fn a_frond_reference_takes_each_edge_of_estack_into_a_new_component() {
        let (_system, [l1, c2, c3, p4]) = tangent_circles();
        let mut s = Split::new(SplitKind::LineSet);
        let v: Vec<_> = [l1, c2, c3, p4].into_iter().map(|g| s.new_vertex(g)).collect();
        let edges: Vec<_> = [(0, 1), (1, 2), (2, 3), (3, 0)]
            .into_iter()
            .map(|(a, b)| s.new_edge(v[a], v[b], None))
            .collect();
        let old = s.new_component(1);
        s.edge_stack.extend(&edges);
        let degrees: Vec<_> = s.vertices.iter().map(|x| x.degree).collect();
        s.make_frond_reference();
        let c = s.component_list[0];
        assert_ne!(c, old);
        // The top of ESTACK goes first, thus the first edge is the top of the component.
        let component = &s.components[c];
        assert_eq!(component.edges, [edges[3], edges[2], edges[1], edges[0]]);
        assert_eq!(
            (component.kind, component.added, component.split_off, component.father),
            (2, 4, 2, None)
        );
        assert!(edges.iter().all(|&e| s.edges[e].component == Some(c)));
        assert!(s.edge_stack.is_empty());
        assert_eq!(s.vertices.iter().map(|x| x.degree).collect::<Vec<_>>(), degrees);
        // Three edges keep the split-off type 1.
        s.edge_stack.extend(&edges[..3]);
        s.make_frond_reference();
        let c = s.component_list[0];
        assert_eq!((s.components[c].added, s.components[c].split_off), (3, 1));
    }

    #[test]
    fn the_tree_of_the_tangent_circles_agrees_with_the_original() {
        let (mut sys, [l1, c2, _, _]) = tangent_circles();
        let mut s = Split::new(SplitKind::WithAngles);
        let mut flags = SplitFlags::default();
        let root = sys.split_create_fixed_tree(&mut s, l1, &mut flags);
        // Measured in the first object at `order_adjacency_vectors`: A (1) and B (2) of the line, the line (3), and the
        // circle with the point (4).
        assert_eq!(root, 0);
        assert_eq!(s.vertex_list, [3, 2, 1, 0]);
        let g: Vec<_> = s.vertices.iter().map(|v| v.g).collect();
        assert_eq!(g, [l1, l1, l1, c2]);
        let counts: Vec<_> = s
            .vertices
            .iter()
            .map(|v| (v.degree, v.descendants, v.adjacency_count))
            .collect();
        assert_eq!(counts, [(3, 4, 1), (3, 3, 1), (3, 2, 2), (3, 1, 2)]);
        let lows: Vec<_> = s.vertices.iter().map(|v| (v.lowpt1, v.lowpt2)).collect();
        assert_eq!(lows, [(0, 0), (0, 1), (0, 1), (0, 1)]);
        let ends = |e: usize| (s.edges[e].from, s.edges[e].to);
        let adjacency: Vec<Vec<_>> = s
            .vertices
            .iter()
            .map(|v| v.adjacency.iter().map(|&e| ends(e)).collect())
            .collect();
        assert_eq!(
            adjacency,
            [vec![(0, 1)], vec![(1, 2)], vec![(2, 3), (2, 0)], vec![(3, 1), (3, 0)]]
        );
        let fathers: Vec<_> = s.vertices.iter().map(|v| v.father.map(ends)).collect();
        assert_eq!(fathers, [None, Some((0, 1)), Some((1, 2)), Some((2, 3))]);
        assert!(
            s.edges
                .iter()
                .filter(|e| e.bond.is_some())
                .map(|e| (e.from, e.to))
                .eq([(2, 3)])
        );
        assert_eq!(flags.stack.len(), 3);
        // Measured at `split_the_tree`: the sorted lists, the numbers, and the first edges of the paths.
        s.order_adjacency_vectors();
        s.explore_the_tree(root);
        let ends = |e: usize| (s.edges[e].from, s.edges[e].to);
        let adjacency: Vec<Vec<_>> = s
            .vertices
            .iter()
            .map(|v| v.adjacency.iter().map(|&e| (ends(e), s.edges[e].starts_path)).collect())
            .collect();
        assert_eq!(
            adjacency,
            [
                vec![((0, 1), true)],
                vec![((1, 2), false)],
                vec![((2, 3), false), ((2, 0), true)],
                vec![((3, 0), false), ((3, 1), true)],
            ]
        );
        let walk: Vec<_> = s
            .vertices
            .iter()
            .map(|v| (v.number, v.frond_source, v.first_target, v.last_child))
            .collect();
        assert_eq!(
            walk,
            [(1, Some(3), 1, 0), (2, Some(3), 2, 2), (3, None, 3, 3), (4, None, 0, 3)]
        );
        assert_eq!(s.count, 0);
        // Measured at `merge_components`: one component of the type 2 with the split-off type 2, the father A → B,
        // and the six edges from the top A → B, V2 → A, V2 → B, ...
        s.split_the_tree(root);
        let ends = |e: usize| (s.edges[e].from, s.edges[e].to);
        assert_eq!(s.component_list, [0]);
        let c = &s.components[0];
        assert_eq!((c.kind, c.split_off, c.added), (2, 2, 6));
        assert_eq!(c.father.map(ends), Some((0, 1)));
        let edges: Vec<_> = c.edges.iter().rev().map(|&e| ends(e)).collect();
        assert_eq!(edges, [(0, 1), (3, 0), (3, 1), (2, 3), (2, 0), (1, 2)]);
        assert!(s.edges.iter().all(|e| e.component == Some(0)));
        assert!(s.vertices.iter().all(|v| v.degree == 0));
        assert!(s.tstack.is_empty() && s.edge_stack.is_empty());
        s.merge_components(|_| None, |_| false, None);
        // The one component is the head, thus no split-off occurs.
        assert!(s.split_off_order().is_empty());
        // The full split of the component gives the same result and removes the graph.
        let mut s = Split::new(SplitKind::WithoutAngles);
        let mut flags = SplitFlags::default();
        sys.split_connected_component(&mut s, l1, &mut flags);
        assert!(s.vertices.is_empty() && s.vertex_of.is_empty() && s.component_list.is_empty());
        assert_eq!(flags.stack.len(), 3);
    }

    #[test]
    fn a_frond_merges_the_triples_after_its_target_and_the_tree_arc_removes_them() {
        let mut s = split_of(&[1, 2, 3, 4, 5]);
        let end = super::Triple { h: 0, a: None, b: None };
        s.tstack = vec![
            end,
            super::Triple {
                h: 5,
                a: Some(1),
                b: Some(4),
            },
        ];
        let e = s.new_edge(3, 0, None);
        s.edges[e].starts_path = true;
        s.pass_down_frond(e, 3, 0);
        assert_eq!(
            s.tstack,
            [
                end,
                super::Triple {
                    h: 5,
                    a: Some(0),
                    b: Some(4)
                }
            ]
        );
        s.back_over_tree_arc(e, 3, 0);
        assert!(s.tstack.is_empty());
        // A tree arc that does not start a path removes the triples (h, a, b) with a < v < b and h less than the
        // first frond source of v.
        s.tstack = vec![super::Triple {
            h: 3,
            a: Some(0),
            b: Some(4),
        }];
        s.vertices[3].lowpt1 = 0;
        s.vertices[2].frond_source = Some(4);
        let arc = s.new_edge(2, 3, None);
        s.back_over_tree_arc(arc, 2, 3);
        assert!(s.tstack.is_empty());
    }

    /// The values of the original in `k2c_over_defined` (the vertex i has the number i + 1): the tree arc 4 → 5
    /// starts a path, and `add_triple_to_tstack(5, 1, 4)` removes the triple (6, 2, 6) of the frond 6 → 2. TSTACK
    /// then has (6, 1, 6) and the end mark on its top.
    #[test]
    fn a_tree_arc_to_a_child_with_a_lower_point_puts_a_triple_below_the_end_mark() {
        let mut s = split_of(&[1, 2, 3, 4, 5, 6]);
        let end = super::Triple { h: 0, a: None, b: None };
        let triple = |h, a, b| super::Triple {
            h,
            a: Some(a),
            b: Some(b),
        };
        s.tstack = vec![end, triple(6, 1, 5)];
        s.vertices[4].lowpt1 = 0;
        let e = s.new_edge(3, 4, None);
        s.edges[e].starts_path = true;
        s.pass_down_tree_arc(e, 3, 4);
        assert_eq!(s.tstack, [end, triple(6, 0, 5), end]);
        // With no triple to remove, the triple has the arguments.
        s.tstack = vec![end];
        s.add_triple_to_tstack(5, 0, 3);
        assert_eq!(s.tstack, [end, triple(5, 0, 3)]);
        // A child that starts a component puts only the end mark.
        s.tstack.clear();
        s.vertices[4].lowpt1 = 3;
        s.pass_down_tree_arc(e, 3, 4);
        assert_eq!(s.tstack, [end]);
    }

    /// The graph of the first split object of `k2c_over_defined` at `split_the_tree`. The vertex i has the number
    /// i + 1. The vertices 1 and 2 are A and B. The vertex 3 has a frond to A, and 5 and 6 have fronds to A and B.
    ///
    /// `gdb` measured the numbers, the flags of the first edges of the paths, the sequence of the edges, the stacks,
    /// and these values of the vertices 3 to 6: lowpt1, the descendants, the degree, and the first target. The other
    /// values (lowpt2, the last child, the frond source, and the degrees and first targets of A and B) come from
    /// the rules of `create_tree` and `explore_the_tree` for this graph.
    fn over_defined_graph() -> Split {
        let mut s = split_of(&[1, 2, 3, 4, 5, 6]);
        // The sorted adjacency lists: the target and the flag of the first edge of a path.
        let adjacency: [&[(usize, bool)]; 6] = [
            &[(1, true)],
            &[(2, false)],
            &[(3, false), (0, true)],
            &[(5, false), (4, true)],
            &[(0, false), (1, true)],
            &[(0, false), (1, true)],
        ];
        for (v, list) in adjacency.iter().enumerate() {
            for &(w, starts_path) in *list {
                let e = s.new_edge(v, w, None);
                s.edges[e].starts_path = starts_path;
                if v < w {
                    s.vertices[w].father = Some(e);
                }
            }
            s.vertices[v].adjacency.reverse();
            s.vertices[v].adjacency_count = i32::try_from(list.len()).expect("a short list");
        }
        // lowpt1, lowpt2, descendants, degree, first target, last child, and frond source.
        let values = [
            (0, 0, 6, 4, 1, 0, Some(5)),
            (0, 1, 5, 4, 2, 2, Some(5)),
            (0, 1, 4, 3, 3, 3, None),
            (0, 1, 3, 3, 5, 4, None),
            (0, 1, 1, 3, 0, 4, None),
            (0, 1, 1, 3, 0, 5, None),
        ];
        for (vertex, (low1, low2, descendants, degree, first, last, source)) in s.vertices.iter_mut().zip(values) {
            vertex.lowpt1 = low1;
            vertex.lowpt2 = low2;
            vertex.descendants = descendants;
            vertex.degree = degree;
            vertex.first_target = first;
            vertex.last_child = last;
            vertex.frond_source = source;
        }
        s
    }

    /// The original finds no separation pair in `k2c_over_defined`: one component of the type 2 gets the ten
    /// edges in the measured sequence, and the stacks become empty.
    #[test]
    fn the_over_defined_graph_gives_one_component_with_the_measured_edges() {
        let mut s = over_defined_graph();
        s.split_the_tree(0);
        let ends = |e: usize| (s.edges[e].from, s.edges[e].to);
        assert_eq!(s.component_list, [0]);
        let c = &s.components[0];
        assert_eq!((c.kind, c.split_off, c.added), (2, 2, 10));
        assert_eq!(c.father.map(ends), Some((0, 1)));
        let edges: Vec<_> = c.edges.iter().map(|&e| ends(e)).collect();
        assert_eq!(
            edges,
            [
                (1, 2),
                (2, 0),
                (2, 3),
                (3, 4),
                (4, 1),
                (4, 0),
                (3, 5),
                (5, 1),
                (5, 0),
                (0, 1)
            ]
        );
        assert!(s.vertices.iter().all(|v| v.degree == 0));
        assert!(s.tstack.is_empty() && s.edge_stack.is_empty());
    }

    #[test]
    fn the_two_components_of_the_over_defined_rectangle_do_not_merge() {
        // Step 62 of `c8_over_defined_rectangle`: the tail of the type 0, then the head of the type 2. The father
        // edge of the tail is in the head.
        let no_drag = |_| None;
        let mut s = split_of(&[1, 2, 3]);
        let tail = s.new_component(0);
        s.merge_components(no_drag, |_| false, None);
        assert!(s.split_off_order().is_empty());
        let head = s.new_component(2);
        let (inner, father) = (s.new_edge(1, 2, None), s.new_edge(0, 1, None));
        s.add_edge_to_component(tail, inner);
        s.add_edge_to_component(head, father);
        s.components[tail].father = Some(father);
        assert!(!s.invalid_component(tail) && !s.invalid_component(head));
        s.merge_components(no_drag, |_| false, None);
        // A point at the end +72 of the top edge with no drag status does not merge.
        s.merge_components(|_| Some(false), |_| true, None);
        // The tail of the type 0 gets `split_off_one_point`, and the head gets no split-off.
        assert_eq!((s.split_off_order(), s.components[tail].kind), (vec![tail], 0));
        // A dragged point with no regenerated parametric end does not merge.
        s.merge_components(|_| Some(true), |_| false, None);
        assert_eq!(s.split_off_order(), [tail]);
        // A dragged point with a regenerated parametric end merges the tail into the head.
        let mut copy = s.clone();
        copy.merge_components(|_| Some(true), |_| true, None);
        assert_eq!(copy.component_list, [head]);
        // An edge of a type that is not 0 makes the component invalid: the tail merges into the component of its
        // father edge. The edge of the tail goes below the edges of the head.
        s.edges[inner].kind = 1;
        assert!(s.invalid_component(tail));
        s.merge_components(no_drag, |_| false, None);
        assert_eq!(s.component_list, [head]);
        let c = &s.components[head];
        assert_eq!(
            (c.edges.as_slice(), c.added, c.split_off),
            ([inner, father].as_slice(), 2, 1)
        );
        assert_eq!(s.edges[inner].component, Some(head));
    }

    #[test]
    fn the_second_object_refuses_an_angle_and_a_passive_pair_stops_the_walk() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([0.0, 0.0], [1.0, 1.0])),
        ]);
        app.dimensions.insert(10, (DType::Angle, 0.5));
        let mut sys = System::new(app, 1.0e-8, 1000.0);
        let l1 = sys.add_g(AppPtr::from_addr(1)).expect("a geometry");
        let l2 = sys.add_g(AppPtr::from_addr(2)).expect("a geometry");
        let d = sys.add_d(AppPtr::from_addr(10), l1, l2).expect("a dimension");
        assert!(sys.split_d_allowed(SplitKind::WithAngles, d));
        assert!(!sys.split_d_allowed(SplitKind::WithoutAngles, d));
        assert!(!sys.split_d_allowed(SplitKind::LineSet, d));
        // `passify_all_active` of the circle 3 of `o4_tangent_circles` makes the bonds of its neighbours passive. Thus
        // the bond of the circle to the line has a passive pair.
        let (sys, [l1, _, c3, _]) = tangent_circles();
        let h = nodes_of(&sys.bonds, &sys.bond_lists, sys.g_nodes[c3].bonds)
            .into_iter()
            .find(|&h| sys.split_partner(h).1 == l1)
            .expect("the tangent 12");
        assert!(sys.bonds[sys.split_partner(h).0].passive);
        assert!(!sys.split_propagate_down(h, false));
        assert!(sys.split_propagate_down(h, true));
    }

    #[test]
    fn the_reset_of_the_flags_keeps_the_other_nodes_in_the_reverse_sequence() {
        let (mut sys, [l1, c2, c3, p4]) = tangent_circles();
        let main = sys.main;
        let unresolved = sys.partitions[main].unresolved;
        let resolved = sys.partitions[main].resolved;
        for (g, list) in [(l1, unresolved), (c2, unresolved), (c3, resolved), (p4, resolved)] {
            move_to_list(&mut sys.g_nodes, &mut sys.g_lists, g, Some(list), None);
        }
        let mut flags = SplitFlags {
            stack: vec![c3, l1, p4, c2],
        };
        sys.split_reset_flags(main, &mut flags);
        // Three calls: the third call gives the reverse sequence.
        assert_eq!(flags.stack, [p4, c3]);
    }

    #[test]
    fn the_three_objects_of_the_tangent_circles_give_false_and_change_no_list() {
        let (mut sys, [l1, c2, _, p4]) = tangent_circles();
        let main = sys.main;
        let unresolved = sys.partitions[main].unresolved;
        for g in [p4, c2, l1] {
            move_to_list(&mut sys.g_nodes, &mut sys.g_lists, g, Some(unresolved), None);
        }
        let before = nodes_of(&sys.g_nodes, &sys.g_lists, unresolved);
        assert_eq!(before, [l1, c2, p4]);
        // The line set object starts at the circle (the partner of the first bond of the line). The walk gets to the
        // three nodes. The circle and the point are not lines, thus `record_line_sets` keeps them.
        let mut s = Split::new(SplitKind::LineSet);
        let mut flags = SplitFlags::default();
        sys.split_line_set_component(&mut s, l1, &mut flags);
        assert_eq!(flags.stack.len(), 3);
        assert_eq!(flags.stack[0], c2);
        assert!(flags.contains(l1) && flags.contains(p4));
        // The original calls `record_line_sets` (measured), thus the parallel class of the line is not 0.
        let mut walk = super::LineSetWalk::default();
        let max = sys.split_get_max_line_set(&s, c2, &mut walk, &mut super::SplitFlags::default(), 0);
        assert!(max > 0, "the parallel class of the line is {max}");
        let mut counts = vec![0; usize::try_from(2 * max + 1).expect("a size")];
        let (mut others, mut fixed) = (Vec::new(), Vec::new());
        sys.split_record_line_sets(&s, c2, max, &mut counts, &mut others, &mut fixed, &mut walk);
        assert_eq!(counts.iter().sum::<i32>(), 1);
        assert!(counts.iter().all(|&n| n <= 1));
        assert_eq!(others.len(), 2);
        assert!(others.contains(&c2) && others.contains(&p4));
        assert_eq!(fixed.len(), 2);
        assert!(fixed.contains(&l1) && fixed.contains(&p4));
        assert!(walk.path.is_empty() && walk.visited.is_empty());
        assert!(!sys.split_reducible_run(main));
        assert_eq!(nodes_of(&sys.g_nodes, &sys.g_lists, unresolved), before);
        // The full function with its entry test: the circle is movable.
        assert!(!sys.split_reducible(main, true));
    }

    /// A measured vertex at the root call of `split_the_tree`, with the numbers 1 to n: lowpt1, lowpt2, the
    /// descendants, the degree, the first target, the last child, the frond source (0 for none), and the adjacency
    /// list from the head (the target and the flag of the first edge of a path).
    type MeasuredVertex = (i32, i32, i32, i32, i32, i32, i32, &'static [(i32, bool)]);

    /// A split from the measured vertices. A vertex with the number n has the index n − 1. An edge to a higher number
    /// is the tree arc of its target. O(n + e).
    fn measured_graph(rows: &[MeasuredVertex]) -> Split {
        let numbers: Vec<i32> = (1..=i32::try_from(rows.len()).expect("a short list")).collect();
        let mut s = split_of(&numbers);
        let index = |n: i32| usize::try_from(n - 1).expect("a number of 1 or more");
        for (v, &(low1, low2, descendants, degree, first, last, source, adjacency)) in rows.iter().enumerate() {
            for &(w, starts_path) in adjacency {
                let e = s.new_edge(v, index(w), None);
                s.edges[e].starts_path = starts_path;
                if index(w) > v {
                    s.vertices[index(w)].father = Some(e);
                }
            }
            let vertex = &mut s.vertices[v];
            vertex.adjacency.reverse();
            vertex.adjacency_count = i32::try_from(adjacency.len()).expect("a short list");
            vertex.lowpt1 = index(low1);
            vertex.lowpt2 = index(low2);
            vertex.descendants = descendants;
            vertex.degree = degree;
            vertex.first_target = index(first);
            vertex.last_child = index(last);
            vertex.frond_source = (source > 0).then(|| index(source));
        }
        s
    }

    /// A measured component: the type, the split-off type, and the edges from the top (the numbers of the two ends,
    /// and `true` for an edge with a virtual partner).
    type MeasuredComponent = (i32, i32, Vec<(i32, i32, bool)>);

    /// The components from the head of the list. O(e).
    fn measured_components(s: &Split) -> Vec<MeasuredComponent> {
        s.component_list
            .iter()
            .map(|&c| {
                let component = &s.components[c];
                let edges = component
                    .edges
                    .iter()
                    .rev()
                    .map(|&e| {
                        let edge = &s.edges[e];
                        (s.number(edge.from), s.number(edge.to), edge.partner.is_some())
                    })
                    .collect();
                (component.kind, component.split_off, edges)
            })
            .collect()
    }

    #[test]
    fn a_virtual_pair_has_two_partners_in_the_extra_list_only() {
        let mut s = split_of(&[1, 2, 3]);
        let (e1, e2) = s.make_virtual_pair(2, 0, true);
        assert_eq!((s.edges[e1].from, s.edges[e1].to), (2, 0));
        assert_eq!((s.edges[e2].from, s.edges[e2].to), (0, 2));
        assert_eq!((s.edges[e1].partner, s.edges[e2].partner), (Some(e2), Some(e1)));
        assert_eq!(s.extra_edges, [e2, e1]);
        assert!(s.vertices.iter().all(|v| v.adjacency.is_empty()));
        let (e3, e4) = s.make_virtual_pair(1, 0, false);
        assert_eq!((s.edges[e4].from, s.edges[e4].to), (1, 0));
        assert_eq!(s.edges[e3].bond, None);
        s.reset();
        assert!(s.extra_edges.is_empty() && s.edges.is_empty());
    }

    /// Step 33 of `c8_over_defined`, the first object (measured with `gdb`): the triple (6, 3, 5) of TSTACK at the
    /// tree arc from 3 to 4 makes a polygon with the virtual edge from 5 to 3. The partner goes into the head.
    #[test]
    fn the_triple_of_the_over_defined_triangle_makes_a_polygon_with_a_virtual_edge() {
        let mut s = measured_graph(&[
            (1, 1, 6, 3, 2, 1, 5, &[(2, true)]),
            (1, 2, 5, 3, 3, 3, 5, &[(3, false)]),
            (1, 2, 4, 4, 4, 4, 6, &[(4, false), (1, true)]),
            (1, 2, 3, 3, 5, 5, 6, &[(5, false)]),
            (1, 2, 2, 4, 1, 6, 0, &[(1, false), (2, true), (6, true)]),
            (3, 4, 1, 3, 3, 6, 0, &[(3, false), (4, true)]),
        ]);
        s.split_the_tree(0);
        let head = (
            2,
            2,
            vec![
                (1, 2, false),
                (5, 1, false),
                (5, 2, false),
                (3, 5, true),
                (3, 1, false),
                (2, 3, false),
            ],
        );
        let tail = (
            1,
            2,
            vec![
                (5, 3, true),
                (6, 3, false),
                (6, 4, false),
                (5, 6, false),
                (4, 5, false),
                (3, 4, false),
            ],
        );
        assert_eq!(measured_components(&s), [head, tail]);
        assert_eq!(s.partner_component(s.component_list[1]), Some(s.component_list[0]));
        assert!(s.tstack.is_empty() && s.edge_stack.is_empty());
        // The polygon and the head stay (measured: no merge).
        s.follow_copies();
        s.merge_components(|_| None, |_| false, None);
    }

    /// The walk of the free nodes of the second object in step 62 of `c8_over_defined_rectangle` (measured with
    /// `gdb`): two pairs of the type 1 and a triple of TSTACK with `v` as the father of b. The second pair at the
    /// tree arc from 3 to 4 has the father 2 of 3 as its low point: the tree arc from 2 to 3 becomes virtual, and a
    /// bond gets its copy.
    #[test]
    fn the_free_walk_of_the_rectangle_makes_the_bond_of_a_tree_arc() {
        let mut s = measured_graph(&[
            (1, 1, 5, 3, 2, 1, 5, &[(2, true)]),
            (1, 2, 4, 4, 5, 3, 4, &[(5, false), (3, true)]),
            (1, 2, 2, 3, 1, 4, 0, &[(1, false), (4, true)]),
            (2, 4, 1, 2, 2, 4, 0, &[(2, false)]),
            (1, 5, 1, 2, 1, 5, 0, &[(1, false)]),
        ]);
        let arc = s.vertices[2].father.expect("the tree arc from 2 to 3");
        s.split_the_tree(0);
        let components = measured_components(&s);
        assert_eq!(
            components,
            [
                (2, 0, vec![(1, 2, false), (2, 1, true), (2, 1, true)]),
                (1, 1, vec![(2, 1, true), (3, 1, false), (2, 3, true)]),
                (1, 0, vec![(3, 2, true), (3, 2, true), (2, 3, false)]),
                (1, 1, vec![(3, 2, true), (4, 2, false), (3, 4, false)]),
                (1, 1, vec![(2, 1, true), (5, 1, false), (2, 5, false)]),
            ]
        );
        let copy = s.edges[arc].copy.expect("the tree arc keeps its copy at +104");
        assert!(s.edges[copy].starts_path && s.edges[copy].partner.is_none());
        assert_eq!(s.edges[copy].component, Some(s.component_list[2]));
        assert!(s.edge_stack.is_empty());
        assert!(s.vertices.iter().all(|v| v.degree >= 0));
        s.merge_components(|_| None, |_| false, None);
    }

    /// The first walk of the first object in `c8_polygon` (measured with `gdb`): the frond from 7 to its father 6
    /// makes a multiple bond, and the tree arc from 6 to 7 becomes virtual. Then the triple (9, 3, 9) of TSTACK makes
    /// a polygon of 11 edges with the virtual edge from 9 to 3.
    #[test]
    fn the_frond_to_the_father_in_the_polygon_makes_a_multiple_bond() {
        let mut s = measured_graph(&[
            (1, 1, 9, 3, 2, 1, 9, &[(2, true)]),
            (1, 2, 8, 3, 3, 3, 9, &[(3, false)]),
            (1, 2, 7, 4, 4, 4, 6, &[(4, false), (1, true)]),
            (1, 2, 6, 3, 5, 5, 6, &[(5, false)]),
            (1, 2, 5, 3, 6, 6, 8, &[(6, false)]),
            (1, 2, 4, 5, 7, 7, 7, &[(7, false), (3, true), (4, true)]),
            (1, 2, 3, 4, 8, 8, 9, &[(8, false), (6, true)]),
            (1, 2, 2, 3, 9, 9, 0, &[(9, false), (5, true)]),
            (1, 2, 1, 4, 1, 9, 0, &[(1, false), (2, true), (7, true)]),
        ]);
        s.split_the_tree(0);
        let head = vec![
            (1, 2, false),
            (9, 1, false),
            (9, 2, false),
            (3, 9, true),
            (3, 1, false),
            (2, 3, false),
        ];
        let polygon = vec![
            (9, 3, true),
            (9, 7, false),
            (8, 9, false),
            (8, 5, false),
            (7, 8, false),
            (6, 7, true),
            (6, 3, false),
            (6, 4, false),
            (5, 6, false),
            (4, 5, false),
            (3, 4, false),
        ];
        let bond = vec![(7, 6, true), (6, 7, false), (7, 6, false)];
        assert_eq!(measured_components(&s), [(2, 2, head), (1, 2, polygon), (1, 0, bond)]);
        let arc = s.vertices[6].father.expect("the tree arc from 6 to 7");
        assert_eq!(
            s.edges[arc].copy.map(|e| s.edges[e].component),
            Some(Some(s.component_list[2]))
        );
        s.follow_copies();
        s.merge_components(|_| None, |_| false, None);
    }

    /// The walk of the free nodes of the second object in the second `split_reducible` of step 62 of
    /// `c8_over_defined_rectangle` (measured with `gdb`). The type-1 pair at the tree arc from 4 to 5 finds the frond
    /// from 4 to 1 on the top of ESTACK: a bond. The vertex 3 of degree 2 gives a polygon, and the frond from 4 to 2
    /// then gives a bond of three edges.
    #[test]
    fn the_second_free_walk_of_the_rectangle_makes_two_bonds() {
        let mut s = measured_graph(&[
            (1, 1, 5, 3, 2, 1, 4, &[(2, true)]),
            (1, 2, 4, 3, 3, 3, 4, &[(3, false)]),
            (1, 2, 3, 2, 4, 4, 0, &[(4, false)]),
            (1, 2, 2, 4, 1, 5, 0, &[(1, false), (5, true), (2, true)]),
            (1, 5, 1, 2, 1, 5, 0, &[(1, false)]),
        ]);
        s.split_the_tree(0);
        assert_eq!(
            measured_components(&s),
            [
                (2, 1, vec![(1, 2, false), (4, 1, true), (2, 4, true)]),
                (1, 0, vec![(4, 2, true), (2, 4, true), (4, 2, false)]),
                (1, 1, vec![(4, 2, true), (3, 4, false), (2, 3, false)]),
                (1, 0, vec![(4, 1, true), (4, 1, true), (4, 1, false)]),
                (1, 1, vec![(4, 1, true), (5, 1, false), (4, 5, false)]),
            ]
        );
        assert!(s.edge_stack.is_empty());
        s.merge_components(|_| None, |_| false, None);
    }

    /// Two fronds from 3 to 1, and 1 is not the father 2 of 3: the multiple bond gets the two fronds and a virtual
    /// edge, and the partner goes onto ESTACK.
    #[test]
    fn a_multiple_bond_to_a_vertex_that_is_not_the_father_gets_a_virtual_edge() {
        let mut s = split_of(&[1, 2, 3]);
        let arc = s.new_edge(1, 2, None);
        s.vertices[2].father = Some(arc);
        let fronds = [s.new_edge(2, 0, None), s.new_edge(2, 0, None)];
        let other = s.new_edge(1, 0, None);
        s.edge_stack = vec![other, fronds[0], fronds[1]];
        s.vertices[0].degree = 3;
        s.vertices[2].degree = 3;
        s.make_multiple_bond(2, 0);
        let bond = s.component_list[0];
        let (e1, e2) = (s.extra_edges[1], s.extra_edges[0]);
        assert_eq!(s.components[bond].edges, [fronds[1], fronds[0], e1]);
        assert_eq!((s.components[bond].kind, s.components[bond].split_off), (1, 0));
        assert_eq!(s.edge_stack, [other, e2]);
        assert_eq!((s.edges[e2].from, s.edges[e2].to), (2, 0));
        assert_eq!((s.vertices[0].degree, s.vertices[2].degree), (2, 2));
        assert_eq!(s.edges[arc].partner, None);
    }

    /// The father edge of a component of the type 0 moves along the copies (+104). A component of the type 2 keeps
    /// its father edge.
    #[test]
    fn the_father_edge_of_a_one_point_component_goes_to_the_last_copy() {
        let mut s = split_of(&[1, 2, 3]);
        let arc = s.new_edge(0, 1, None);
        let first = s.new_extra_edge(0, 1);
        let last = s.new_extra_edge(0, 1);
        s.edges[arc].copy = Some(first);
        s.edges[first].copy = Some(last);
        let one = s.new_component(0);
        let two = s.new_component(2);
        s.components[one].father = Some(arc);
        s.components[two].father = Some(arc);
        s.follow_copies();
        assert_eq!(s.components[one].father, Some(last));
        assert_eq!(s.components[two].father, Some(arc));
    }

    #[test]
    fn a_bond_with_one_real_and_one_virtual_edge_merges() {
        let mut s = split_of(&[1, 2]);
        // The walks do not include the head of the list: the last new component.
        let bond = s.new_pair_component(0);
        let head = s.new_component(2);
        let (e1, e2) = s.make_virtual_pair(1, 0, true);
        s.add_edge(head, e2);
        s.add_edge(bond, e1);
        assert!(!s.two_of_a_kind(bond));
        assert_eq!(s.partner_component(bond), Some(head));
        let mut two = s.clone();
        // The bond merges into the head: the virtual pair goes, and the head has no edge.
        s.merge_components(|_| None, |_| false, None);
        assert_eq!(s.component_list, [head]);
        let c = &s.components[head];
        assert!(c.edges.is_empty() && c.added == 0 && c.split_off == 2);
        assert!(s.extra_edges.is_empty() && s.erased_edges.contains(&e1) && s.erased_edges.contains(&e2));
        let (e3, _) = two.make_virtual_pair(1, 0, true);
        two.add_edge(bond, e3);
        assert!(two.two_of_a_kind(bond));
        // The bond has no real edge: it is invalid, and it merges.
        assert!(two.invalid_component(bond));
    }

    #[test]
    fn the_bond_of_the_polygon_merges_in_the_place_of_its_partner() {
        // Step 87 of `c8_polygon`: the bond C of three edges merges into the polygon B of the partner of its top
        // edge. The pairs are the vertex numbers, the bottom first.
        let mut s = split_of(&[1, 2, 3, 4, 5, 6, 7, 8, 9]);
        let polygon = s.new_pair_component(1);
        let bond = s.new_pair_component(0);
        let edge = |s: &mut Split, (a, b): (usize, usize)| s.new_edge(a - 1, b - 1, None);
        for pair in [(3, 4), (4, 5), (5, 6), (6, 4), (6, 3)] {
            let e = edge(&mut s, pair);
            s.add_edge(polygon, e);
        }
        let (arc, virtual_edge) = s.make_virtual_pair(5, 6, true);
        s.add_edge(polygon, arc);
        for pair in [(7, 8), (8, 5), (8, 9), (9, 7)] {
            let e = edge(&mut s, pair);
            s.add_edge(polygon, e);
        }
        let (top, _) = s.make_virtual_pair(8, 2, true);
        s.add_edge(polygon, top);
        for pair in [(7, 6), (6, 7)] {
            let e = edge(&mut s, pair);
            s.add_edge(bond, e);
        }
        s.add_edge(bond, virtual_edge);
        assert_eq!((s.components[polygon].added, s.components[polygon].split_off), (11, 2));
        s.merge(bond);
        let numbers = |s: &Split, c: ComponentId| -> Vec<(i32, i32)> {
            s.components[c]
                .edges
                .iter()
                .rev()
                .map(|&e| (s.number(s.edges[e].from), s.number(s.edges[e].to)))
                .collect()
        };
        assert_eq!(
            numbers(&s, polygon),
            [
                (9, 3),
                (9, 7),
                (8, 9),
                (8, 5),
                (7, 8),
                (7, 6),
                (6, 7),
                (6, 3),
                (6, 4),
                (5, 6),
                (4, 5),
                (3, 4)
            ]
        );
        let c = &s.components[polygon];
        assert_eq!(
            (c.added, c.split_off, s.component_list.as_slice()),
            (12, 2, [polygon].as_slice())
        );
        assert!(s.erased_edges.contains(&arc) && s.erased_edges.contains(&virtual_edge));
        assert!(s.components[bond].edges.is_empty());
        // A walk from the tail cannot read the erased bond.
        let stop = std::panic::catch_unwind(|| s.previous_component(bond)).expect_err("a panic");
        let text = stop
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| stop.downcast_ref::<&str>().map(|t| (*t).to_owned()))
            .unwrap_or_default();
        assert!(text.contains("0x9b9770"), "{text}");
    }

    /// A split with the vertices of the numbers `numbers`, each with itself as its two low points.
    fn split_of(numbers: &[i32]) -> Split {
        let mut s = Split::new(SplitKind::WithAngles);
        let g = Arena::<GNode>::new().next_id();
        for _ in numbers {
            s.new_vertex(g);
        }
        for (v, &n) in numbers.iter().enumerate() {
            s.vertices[v].number = n;
        }
        s
    }

    #[test]
    fn a_new_vertex_goes_to_the_head_and_gets_the_next_number() {
        let s = split_of(&[1, 2, 3]);
        assert_eq!(s.vertex_list, [2, 1, 0]);
        assert_eq!(s.count, 3);
        assert_eq!(s.vertices[2].descendants, 1);
        assert_eq!((s.vertices[2].lowpt1, s.vertices[2].lowpt2), (2, 2));
    }

    #[test]
    fn a_frond_to_a_lower_vertex_moves_the_first_low_point_to_the_second() {
        let mut s = split_of(&[1, 2, 3, 4]);
        s.lowpts_on_frond(3, 0);
        assert_eq!((s.vertices[3].lowpt1, s.vertices[3].lowpt2), (0, 3));
        s.lowpts_on_frond(3, 1);
        assert_eq!((s.vertices[3].lowpt1, s.vertices[3].lowpt2), (0, 1));
        // A number that is not between the two low points changes nothing.
        s.lowpts_on_frond(3, 2);
        assert_eq!((s.vertices[3].lowpt1, s.vertices[3].lowpt2), (0, 1));
    }

    #[test]
    fn a_fake_frond_has_no_bond_and_its_type_and_counts_the_two_degrees() {
        let mut s = split_of(&[1, 2, 3]);
        let e = s.make_fake_frond(2, 0, 1);
        let edge = &s.edges[e];
        assert_eq!((edge.from, edge.to, edge.bond, edge.kind), (2, 0, None, 1));
        assert_eq!(s.vertices[2].adjacency, [e]);
        assert_eq!((s.vertices[2].degree, s.vertices[2].adjacency_count), (1, 1));
        assert_eq!((s.vertices[0].degree, s.vertices[0].adjacency_count), (1, 0));
        // Slot 6 makes the vertex 0 the first low point of the vertex 2.
        assert_eq!((s.vertices[2].lowpt1, s.vertices[2].lowpt2), (0, 2));
    }

    #[test]
    fn a_tree_arc_takes_the_low_points_of_the_child() {
        let mut s = split_of(&[1, 2, 3, 4]);
        s.vertices[3].lowpt1 = 0;
        s.vertices[3].lowpt2 = 1;
        s.vertices[2].lowpt1 = 0;
        s.lowpts_on_tree_arc(2, 3);
        // The same first low point: the second is the lower of the two second low points.
        assert_eq!((s.vertices[2].lowpt1, s.vertices[2].lowpt2), (0, 1));
        let mut s = split_of(&[1, 2, 3, 4]);
        s.vertices[3].lowpt1 = 0;
        s.vertices[3].lowpt2 = 1;
        s.lowpts_on_tree_arc(2, 3);
        assert_eq!((s.vertices[2].lowpt1, s.vertices[2].lowpt2), (0, 1));
    }

    #[test]
    fn the_buckets_sort_each_adjacency_list_by_phi() {
        // The tree of the first object of `o4_tangent_circles` before `order_adjacency_vectors` (measured): A (1), B (2),
        // the line (3), and the circle (4). The circle has the fronds to B and to A, the line has the tree arc to the
        // circle and the frond to A.
        let mut s = split_of(&[1, 2, 3, 4]);
        for &(from, to) in &[(0, 1), (1, 2), (2, 0), (2, 3), (3, 0), (3, 1)] {
            s.new_edge(from, to, None);
            s.vertices[from].adjacency_count += 1;
        }
        s.vertices[2].lowpt2 = 1;
        s.vertices[3].lowpt1 = 0;
        s.vertices[3].lowpt2 = 1;
        assert_eq!(s.vertices[3].adjacency, [5, 4]);
        s.order_adjacency_vectors();
        // The frond to A (φ = 4) is before the frond to B (φ = 7). The tree arc (φ = 3) is before the frond (φ = 4).
        assert_eq!(s.vertices[3].adjacency, [4, 5]);
        assert_eq!(s.vertices[2].adjacency, [3, 2]);
        assert_eq!(
            s.edges[3],
            Edge {
                bond: None,
                starts_path: false,
                from: 2,
                to: 3,
                kind: 0,
                component: None,
                partner: None,
                copy: None,
            }
        );
    }
}
