//! The order of the node lists before the resolve: `sort_in_order_dcm`, `order_fn`, and the order criteria
//! (notes section 103).
//!
//! `DCM2_idimension_system::order_dcm` (0x635cc0) sorts the unknown list, the dimension list, and the radius
//! list with these functions. The criteria use tolerant compares, which are not transitive. Thus the port uses
//! the heap of the original with the same insertion order, and not a library sort.
//!
//! The tests of the criteria come from the disassembly of 0x5f49b0 and 0x400500. Each tolerant test is
//! `comisd x, y` with `ja`, thus a NaN operand gives no decision. Section 103.3 writes some tests as
//! "not (a ≤ b)", which differs for a NaN.

use d3u::geom::Vec2;

use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::GeometryKind;
use crate::model::list::{Linked, NodeList, move_to_head, nodes_of};

/// The type bits of the four set types (`0x4000380`).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The type bits of the types that are not geometry (`0xA703800`).
const NOT_GEOMETRY_TYPE_BITS: u32 = 0x0A70_3800;
/// The type bits of the types with a position (`0xF847F`, slot 169).
const POSITION_TYPE_BITS: u32 = 0x000F_847F;

/// The facts of a geometry node that the order criterion reads. Each method gives its source in the
/// original. A method is called only when the criterion needs its value, as in the original.
pub trait OrderNodes<N> {
    /// The fixed state (g node +140): 0 fixed, 1 frozen, 2 free.
    fn fixed_state(&self, node: &N) -> i32;
    /// The geometry type (geometry +24).
    fn geometry_kind(&self, node: &N) -> GeometryKind;
    /// The type bit (geometry +28).
    fn type_bit(&self, node: &N) -> u32;
    /// The count at +20 of the bond list (g node +168).
    fn bond_count(&self, node: &N) -> i32;
    /// The count at +20 of the list at g node +176, or `None` for a null list.
    fn second_bond_count(&self, node: &N) -> Option<i32>;
    /// The value of the variable (slot 309), if slot 310 gives a variable node.
    fn variable_value(&self, node: &N) -> Option<f64>;
    /// The number of members of a set: `node_count` of the list of slot 26.
    fn set_member_count(&self, node: &N) -> i32;
    /// The mean position of a set: +584 of the object of slot 228.
    fn set_mean_position(&self, node: &N) -> Vec2;
    /// The direction of a line: geometry slot 52 with `(true, true)`.
    fn line_direction(&self, node: &N) -> Vec2;
    /// The base point of a line: geometry slot 51 with `true`.
    fn line_point(&self, node: &N) -> Vec2;
    /// The two values of a 2D pattern: slot 87 of the geometry of the node of slot 136.
    fn pattern_values(&self, node: &N) -> (f64, f64);
    /// The directions of the two member nodes of a 2D pattern (+528 and +536 of the node of slot 136): their
    /// geometry slot 172 with `(true, true)`.
    fn pattern_member_directions(&self, node: &N) -> (Vec2, Vec2);
    /// The position: geometry slot 169 (`value(true)`). Only called for a type bit of 0xF847F.
    fn position(&self, node: &N) -> Vec2;
    /// The translation of `DCM2_geometry::relative_transform(true)`, for type 26.
    fn relative_translation(&self, node: &N) -> Vec2;
    /// The radius: geometry slot 54 with `true`.
    fn radius(&self, node: &N) -> f64;
    /// The major and the minor radius of an ellipse: geometry slots 57 and 58 with `true`.
    fn ellipse_radii(&self, node: &N) -> (f64, f64);
    /// The direction of an ellipse: geometry slot 56 with `(true, true)`.
    fn ellipse_direction(&self, node: &N) -> Vec2;
}

/// The tolerant compare of the criteria: 1 if `a > b + tol`, −1 if `b − tol > a`, else 0. O(1).
///
/// The original writes the sum as `b + tol` or `tol + b`. The two give the same bits.
fn compare_tolerant(a: f64, b: f64, tol: f64) -> i32 {
    if a > b + tol {
        1
    } else if b - tol > a {
        -1
    } else {
        0
    }
}

/// Return the order of two geometry nodes: `DCM2_g_node::dcm_order_criterion_calc(b)` (0x5f49b0). O(1).
///
/// The result is 1 if `a` comes first, −1 if `b` comes first, and 0 if the criterion does not decide.
/// `linear` and `angular` are the resolutions of the manager globals of `a` (+88 and +96).
#[must_use]
pub fn g_node_criterion<N: PartialEq, S: OrderNodes<N> + ?Sized>(
    nodes: &S,
    a: &N,
    b: &N,
    linear: f64,
    angular: f64,
) -> i32 {
    if a == b {
        return 0;
    }
    let (fa, fb) = (nodes.fixed_state(a) == 0, nodes.fixed_state(b) == 0);
    if fa != fb {
        return if fb { -1 } else { 1 };
    }
    let (ta, tb) = (nodes.geometry_kind(a).0, nodes.geometry_kind(b).0);
    if ta != tb {
        return if ta < tb { 1 } else { -1 };
    }
    let (ca, cb) = (nodes.bond_count(a), nodes.bond_count(b));
    if ca != cb {
        return if ca < cb { 1 } else { -1 };
    }
    let (sa, sb) = (
        nodes.second_bond_count(a).unwrap_or(0),
        nodes.second_bond_count(b).unwrap_or(0),
    );
    if sa != sb {
        return if sb > sa { 1 } else { -1 };
    }
    match (nodes.variable_value(a), nodes.variable_value(b)) {
        (Some(_), None) => return -1,
        (None, Some(_)) => return 1,
        (Some(va), Some(vb)) => {
            // `ucomisd` with `jp` and `jz`: only an ordered equality gives 0.
            if va == vb {
                return 0;
            }
            return if va > vb { 1 } else { -1 };
        }
        (None, None) => {}
    }
    let bit = nodes.type_bit(a);
    if bit & NOT_GEOMETRY_TYPE_BITS != 0 {
        return 0;
    }
    if bit & SET_TYPE_BITS != 0 {
        return set_criterion(nodes, a, b, linear);
    }
    match ta {
        1 => line_criterion(nodes, a, b, linear, angular),
        25 => pattern_criterion(nodes, a, b, linear, angular),
        _ => other_criterion(nodes, a, b, linear, angular),
    }
}

/// Step 8: the sets. The x and y tests have the opposite sign to the other geometry.
fn set_criterion<N, S: OrderNodes<N> + ?Sized>(nodes: &S, a: &N, b: &N, linear: f64) -> i32 {
    let (ma, mb) = (nodes.set_member_count(a), nodes.set_member_count(b));
    if ma != mb {
        return if ma < mb { 1 } else { -1 };
    }
    let (pa, pb) = (nodes.set_mean_position(a), nodes.set_mean_position(b));
    if pb.x - linear > pa.x {
        1
    } else if pa.x > pb.x + linear {
        -1
    } else if pb.y - linear > pa.y {
        1
    } else if pa.y > linear + pb.y {
        -1
    } else {
        0
    }
}

/// Step 9: the lines. `c = q × d` with the base point q and the direction d.
fn line_criterion<N, S: OrderNodes<N> + ?Sized>(nodes: &S, a: &N, b: &N, linear: f64, angular: f64) -> i32 {
    let (da, db) = (nodes.line_direction(a), nodes.line_direction(b));
    let c = compare_tolerant(da.x.abs(), db.x.abs(), angular);
    if c != 0 {
        return c;
    }
    let ca = nodes.line_point(a).cross(da);
    let cb = nodes.line_point(b).cross(db);
    let c = compare_tolerant(da.y * ca, db.y * cb, linear);
    if c != 0 {
        return c;
    }
    compare_tolerant((-ca) * da.x, (-cb) * db.x, linear)
}

/// Step 10: the 2D patterns.
fn pattern_criterion<N, S: OrderNodes<N> + ?Sized>(nodes: &S, a: &N, b: &N, linear: f64, angular: f64) -> i32 {
    let (va, vb) = (nodes.pattern_values(a), nodes.pattern_values(b));
    let c = compare_tolerant(va.0.abs(), vb.0.abs(), linear);
    if c != 0 {
        return c;
    }
    let c = compare_tolerant(va.1.abs(), vb.1.abs(), linear);
    if c != 0 {
        return c;
    }
    let (da, db) = (nodes.pattern_member_directions(a), nodes.pattern_member_directions(b));
    let c = compare_tolerant(da.0.x.abs(), db.0.x.abs(), angular);
    if c != 0 {
        return c;
    }
    compare_tolerant(da.1.x.abs(), db.1.x.abs(), angular)
}

/// Step 11: the other geometry, by position, then by radius or by the ellipse values.
fn other_criterion<N, S: OrderNodes<N> + ?Sized>(nodes: &S, a: &N, b: &N, linear: f64, angular: f64) -> i32 {
    let position = |n: &N| {
        if nodes.geometry_kind(n) == GeometryKind::RELATIVE_TRANSFORM {
            nodes.relative_translation(n)
        } else if nodes.type_bit(n) & POSITION_TYPE_BITS != 0 {
            nodes.position(n)
        } else {
            Vec2::ZERO
        }
    };
    let (pa, pb) = (position(a), position(b));
    let c = compare_tolerant(pa.x, pb.x, linear);
    if c != 0 {
        return c;
    }
    let c = compare_tolerant(pa.y, pb.y, linear);
    if c != 0 {
        return c;
    }
    match nodes.geometry_kind(a) {
        GeometryKind::CIRCLE => compare_tolerant(nodes.radius(a), nodes.radius(b), linear),
        GeometryKind::ELLIPSE => {
            let (ra, rb) = (nodes.ellipse_radii(a), nodes.ellipse_radii(b));
            let c = compare_tolerant(ra.0, rb.0, linear);
            if c != 0 {
                return c;
            }
            let c = compare_tolerant(ra.1, rb.1, linear);
            if c != 0 {
                return c;
            }
            compare_tolerant(
                nodes.ellipse_direction(a).x.abs(),
                nodes.ellipse_direction(b).x.abs(),
                angular,
            )
        }
        _ => 0,
    }
}

/// Return the order of two dimension nodes: `DCM2_d_node::dcm_order_criterion_calc(b)` (0x400500). O(1).
///
/// The constraint types (+236) first: 1 if the type of `a` is less (signed). Then the criterion of the two g1
/// nodes if they are different nodes, and if it gives 0, the criterion of the two g2 nodes. `g_criterion` is
/// the virtual criterion (slot 24) of a g node.
#[must_use]
pub fn d_node_criterion<G: PartialEq>(
    types: (i32, i32),
    g1: (&G, &G),
    g2: (&G, &G),
    mut g_criterion: impl FnMut(&G, &G) -> i32,
) -> i32 {
    if types.0 != types.1 {
        return if types.0 < types.1 { 1 } else { -1 };
    }
    if g1.0 != g1.1 {
        let c = g_criterion(g1.0, g1.1);
        if c != 0 {
            return c;
        }
    }
    g_criterion(g2.0, g2.1)
}

/// `order_fn(a, b)` (0x730260): `true` if `a` must be nearer the root of the heap than `b`. O(1) plus one
/// criterion.
///
/// With `creation_numbers_only`, only the creation numbers count. Else the criterion decides, and a criterion
/// of 0 gives `cn(a) >= cn(b)`. Only a criterion of 1 gives `true`.
#[must_use]
pub fn order_fn(creation_numbers_only: bool, criterion: impl FnOnce() -> i32, cn_a: i32, cn_b: i32) -> bool {
    if creation_numbers_only {
        return cn_a > cn_b;
    }
    match criterion() {
        0 => cn_a >= cn_b,
        c => c == 1,
    }
}

/// The 40-byte heap object of `sort_in_order_dcm`: a node and its heap index.
#[derive(Debug)]
struct SortItem<N> {
    node: Id<N>,
    heap_index: i32,
}

impl<N> HeapItem for SortItem<N> {
    fn heap_index(&self) -> i32 {
        self.heap_index
    }
    fn set_heap_index(&mut self, index: i32) {
        self.heap_index = index;
    }
}

/// Sort a list: `DCM2_node_list::sort_in_order_dcm(flags, cn_only)` (0x730e20). O(n log n) criteria.
///
/// 1. `sort_sub_lists` runs for each node from the head (slot 25 of the node).
/// 2. With two nodes or more, a heap gets the nodes in the list order, with `before(a, b)` as `order_fn`.
/// 3. Each node that the heap gives moves to the head of the list. Thus the last node becomes the head, and the
///    list from the head is the opposite of the removal order.
pub fn sort_in_order_dcm<N: Linked>(
    nodes: &mut Arena<N>,
    lists: &mut Arena<NodeList<N>>,
    list: Id<NodeList<N>>,
    mut sort_sub_lists: impl FnMut(&mut Arena<N>, Id<N>),
    mut before: impl FnMut(&Arena<N>, Id<N>, Id<N>) -> bool,
) {
    let order = nodes_of(nodes, lists, list);
    for &node in &order {
        sort_sub_lists(nodes, node);
    }
    if order.len() <= 1 {
        return;
    }
    let mut items: Arena<SortItem<N>> = Arena::new();
    let mut heap: Heap<SortItem<N>> = Heap::new();
    for node in nodes_of(nodes, lists, list) {
        let item = items.insert(SortItem { node, heap_index: -1 });
        heap.insert(&mut items, item, |x, y| before(nodes, x.node, y.node));
    }
    while let Some(item) = heap.remove_root(&mut items, |x, y| before(nodes, x.node, y.node)) {
        move_to_head(nodes, lists, items[item].node);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::{Links, move_to_list};

    /// A geometry node of the tests: a free point or a circle with a creation number.
    struct Node {
        kind: GeometryKind,
        fixed: i32,
        bonds: i32,
        position: Vec2,
        radius: f64,
        cn: i32,
        links: Links<Node>,
    }

    impl Linked for Node {
        fn links(&self) -> &Links<Self> {
            &self.links
        }
        fn links_mut(&mut self) -> &mut Links<Self> {
            &mut self.links
        }
    }

    fn point(x: f64, y: f64, cn: i32) -> Node {
        Node {
            kind: GeometryKind::POINT,
            fixed: 2,
            bonds: 0,
            position: Vec2::new(x, y),
            radius: 0.0,
            cn,
            links: Links::default(),
        }
    }

    struct Facts<'a>(&'a Arena<Node>);

    impl OrderNodes<Id<Node>> for Facts<'_> {
        fn fixed_state(&self, n: &Id<Node>) -> i32 {
            self.0[*n].fixed
        }
        fn geometry_kind(&self, n: &Id<Node>) -> GeometryKind {
            self.0[*n].kind
        }
        fn type_bit(&self, n: &Id<Node>) -> u32 {
            self.0[*n].kind.type_bit()
        }
        fn bond_count(&self, n: &Id<Node>) -> i32 {
            self.0[*n].bonds
        }
        fn second_bond_count(&self, _: &Id<Node>) -> Option<i32> {
            None
        }
        fn variable_value(&self, _: &Id<Node>) -> Option<f64> {
            None
        }
        fn set_member_count(&self, _: &Id<Node>) -> i32 {
            unreachable!("no sets in these tests")
        }
        fn set_mean_position(&self, _: &Id<Node>) -> Vec2 {
            unreachable!("no sets in these tests")
        }
        fn line_direction(&self, _: &Id<Node>) -> Vec2 {
            unreachable!("no lines in these tests")
        }
        fn line_point(&self, _: &Id<Node>) -> Vec2 {
            unreachable!("no lines in these tests")
        }
        fn pattern_values(&self, _: &Id<Node>) -> (f64, f64) {
            unreachable!("no patterns in these tests")
        }
        fn pattern_member_directions(&self, _: &Id<Node>) -> (Vec2, Vec2) {
            unreachable!("no patterns in these tests")
        }
        fn position(&self, n: &Id<Node>) -> Vec2 {
            self.0[*n].position
        }
        fn relative_translation(&self, _: &Id<Node>) -> Vec2 {
            unreachable!("no relative transforms in these tests")
        }
        fn radius(&self, n: &Id<Node>) -> f64 {
            self.0[*n].radius
        }
        fn ellipse_radii(&self, _: &Id<Node>) -> (f64, f64) {
            unreachable!("no ellipses in these tests")
        }
        fn ellipse_direction(&self, _: &Id<Node>) -> Vec2 {
            unreachable!("no ellipses in these tests")
        }
    }

    const L: f64 = 1.0e-8;
    const A: f64 = 1.0e-11;

    fn criterion(nodes: &Arena<Node>, a: Id<Node>, b: Id<Node>) -> i32 {
        g_node_criterion(&Facts(nodes), &a, &b, L, A)
    }

    #[test]
    fn the_point_test_vectors_of_the_notes() {
        let mut nodes = Arena::new();
        let p = |nodes: &mut Arena<Node>, x, y| nodes.insert(point(x, y, 0));
        let (a, b) = (p(&mut nodes, 1.0, 0.0), p(&mut nodes, 0.0, 0.0));
        assert_eq!(criterion(&nodes, a, b), 1);
        let (a, b) = (p(&mut nodes, 0.0, 0.0), p(&mut nodes, 0.0, 5.0e-9));
        assert_eq!(criterion(&nodes, a, b), 0);
        let (a, b) = (p(&mut nodes, 0.0, 1.0), p(&mut nodes, 0.0, 0.0));
        assert_eq!(criterion(&nodes, a, b), 1);
        assert_eq!(criterion(&nodes, a, a), 0);
    }

    #[test]
    fn the_criterion_is_not_transitive() {
        let mut nodes = Arena::new();
        let p1 = nodes.insert(point(0.0, 0.0, 0));
        let p2 = nodes.insert(point(0.6e-8, 0.0, 0));
        let p3 = nodes.insert(point(1.2e-8, 0.0, 0));
        assert_eq!(criterion(&nodes, p2, p1), 0);
        assert_eq!(criterion(&nodes, p3, p2), 0);
        assert_eq!(criterion(&nodes, p3, p1), 1);
    }

    #[test]
    fn fixed_nodes_types_and_bonds_come_first() {
        let mut nodes = Arena::new();
        let free = nodes.insert(point(9.0, 0.0, 0));
        let mut fixed = point(0.0, 0.0, 0);
        fixed.fixed = 0;
        let fixed = nodes.insert(fixed);
        assert_eq!(criterion(&nodes, fixed, free), 1);
        assert_eq!(criterion(&nodes, free, fixed), -1);
        let mut circle = point(0.0, 0.0, 0);
        circle.kind = GeometryKind::CIRCLE;
        let circle = nodes.insert(circle);
        assert_eq!(criterion(&nodes, free, circle), 1);
        let mut bonded = point(9.0, 0.0, 0);
        bonded.bonds = 2;
        let bonded = nodes.insert(bonded);
        assert_eq!(criterion(&nodes, free, bonded), 1);
    }

    #[test]
    fn circles_compare_their_radii_after_the_centres() {
        let mut nodes = Arena::new();
        let circle = |r| Node {
            kind: GeometryKind::CIRCLE,
            radius: r,
            ..point(0.0, 0.0, 0)
        };
        let (a, b) = (nodes.insert(circle(2.0)), nodes.insert(circle(1.0)));
        assert_eq!(criterion(&nodes, a, b), 1);
        assert_eq!(criterion(&nodes, b, a), -1);
        let nan = nodes.insert(circle(f64::NAN));
        assert_eq!(criterion(&nodes, nan, b), 0);
    }

    #[test]
    fn order_fn_uses_the_creation_numbers_last() {
        assert!(order_fn(false, || 1, 0, 9));
        assert!(!order_fn(false, || -1, 9, 0));
        assert!(!order_fn(false, || 2, 9, 0));
        assert!(order_fn(false, || 0, 5, 5));
        assert!(!order_fn(false, || 0, 4, 5));
        assert!(order_fn(true, || unreachable!(), 6, 5));
        assert!(!order_fn(true, || unreachable!(), 5, 5));
    }

    #[test]
    fn d_node_criterion_compares_the_types_then_the_ends() {
        let crit = |a: &i32, b: &i32| (b - a).signum();
        assert_eq!(d_node_criterion((0, 1), (&1, &1), (&1, &1), crit), 1);
        assert_eq!(d_node_criterion((3, 1), (&1, &1), (&1, &1), crit), -1);
        assert_eq!(d_node_criterion((0, 0), (&1, &2), (&9, &0), crit), 1);
        assert_eq!(d_node_criterion((0, 0), (&1, &1), (&9, &0), crit), -1);
    }

    #[test]
    fn the_sort_test_vector_of_the_notes() {
        let mut nodes: Arena<Node> = Arena::new();
        let mut lists = Arena::new();
        let list = lists.insert(NodeList::new());
        // Insert p3, p2, p1 at the head: the list is p1, p2, p3.
        for (x, cn) in [(2.0, 3), (1.0, 2), (0.0, 1)] {
            let n = nodes.insert(point(x, 0.0, cn));
            move_to_list(&mut nodes, &mut lists, n, Some(list), None);
        }
        let xs = |nodes: &Arena<Node>, lists: &Arena<NodeList<Node>>| -> Vec<f64> {
            nodes_of(nodes, lists, list)
                .into_iter()
                .map(|n| nodes[n].position.x)
                .collect()
        };
        assert_eq!(xs(&nodes, &lists), [0.0, 1.0, 2.0]);
        sort_in_order_dcm(
            &mut nodes,
            &mut lists,
            list,
            |_, _| {},
            |nodes, a, b| order_fn(false, || criterion(nodes, a, b), nodes[a].cn, nodes[b].cn),
        );
        assert_eq!(xs(&nodes, &lists), [2.0, 1.0, 0.0]);
    }
}
