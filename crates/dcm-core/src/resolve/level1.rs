//! The order of the level-1 nodes: `DCM2_level_1_heap_object` and `level_1_sort_criterion` (0x62db50).
//!
//! The resolve stage puts each pending level-1 node into a [`crate::model::Heap`] and takes the root
//! (notes section 34). This module gives the heap object and the comparison. The comparison reads the
//! node through [`Level1Nodes`], because the node model comes with a later task.

use crate::model::HeapItem;
use crate::model::kinds::GeometryKind;
use crate::resolve::bias::ResolveBias;

/// The heap object of one level-1 node: `DCM2_level_1_heap_object` (0x60 bytes, constructor 0x618390).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Level1Entry<N> {
    /// The heap index (+8). -1 outside a heap.
    pub heap_index: i32,
    /// The node (+16)
    pub node: N,
    /// The key (+24): the s index, or in the modes 0, 4, and 5 with a depth, the `double` at node +264
    pub key: f64,
    /// Globals byte 246 (+32). The comparison does not read it.
    pub byte_246: bool,
    /// 10 epsilon (+40). The comparison does not read it.
    pub epsilon_10: f64,
    /// The resolve bias (+48 and +56)
    pub bias: ResolveBias,
    /// The s index (+64)
    pub s_index: f64,
    /// The key again (+72). The comparison does not read it.
    pub key_copy: f64,
    /// The active bonds of the dimension type 48, `MIDSTAR_CEN` (+80)
    pub midstar_cen: i32,
    /// The active bonds of the dimension type 47, `MIDSTAR_END` (+84)
    pub midstar_end: i32,
    /// The depth at node +272, or the effective depth in the modes 4 and 5 (+88)
    pub depth: i32,
}

impl<N> Level1Entry<N> {
    /// Make a heap object: the constructor (0x618390).
    ///
    /// The two midstar counts are the counts of the active bonds of the node with the dimension types 48 and
    /// 47. The constructor counts them only when the value at +92 of the global data is positive. Otherwise
    /// give 0 and 0.
    #[must_use]
    #[allow(clippy::too_many_arguments)] // The arguments of the original constructor, in its order.
    pub fn new(
        node: N,
        key: f64,
        byte_246: bool,
        epsilon_10: f64,
        bias: ResolveBias,
        depth: i32,
        s_index: f64,
        key_copy: f64,
        midstar: (i32, i32),
    ) -> Self {
        Self {
            heap_index: -1,
            node,
            key,
            byte_246,
            epsilon_10,
            bias,
            s_index,
            key_copy,
            midstar_cen: midstar.0,
            midstar_end: midstar.1,
            depth,
        }
    }
}

impl<N> HeapItem for Level1Entry<N> {
    fn heap_index(&self) -> i32 {
        self.heap_index
    }
    fn set_heap_index(&mut self, index: i32) {
        self.heap_index = index;
    }
}

/// The values of the context that the comparison reads through the nodes. All nodes of one partition share
/// them.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Level1Context {
    /// The solving mode of the partition (+2432), with the internal mode 5
    pub mode: i32,
    /// The linear resolution L (manager globals +88)
    pub linear: f64,
    /// The angular resolution A (manager globals +96)
    pub angular: f64,
    /// 10 epsilon R (manager globals +104)
    pub relative: f64,
    /// The count of the nodes with a bias that is not the default (global data +160)
    pub bias_count: i32,
    /// The midstar count (global data +92)
    pub midstar_count: i32,
}

/// The node functions that the comparison calls.
pub trait Level1Nodes<N> {
    /// The value of the s index of the node (the object at node +256).
    fn s_value(&self, node: &N) -> f64;
    /// The own depth of the node (+272). -1 means no depth.
    fn own_depth(&self, node: &N) -> i32;
    /// `worst_depth` (0x62d7d0). -1 means no depth.
    fn worst_depth(&self, node: &N) -> i32;
    /// `DCM2_g_node::draggable_index` (0x5eec70).
    fn draggable_index(&self, node: &N) -> i32;
    /// The type of the geometry of the node (the geometry at node +208).
    fn geometry_kind(&self, node: &N) -> GeometryKind;
    /// `relative_rank(node, other)`: virtual slot 141 (0x591450 for a geometry node).
    fn relative_rank(&self, node: &N, other: &N) -> i32;
}

/// Return `true` if `b` must be nearer the root than `a`: `level_1_sort_criterion(a, b)` (0x62db50).
///
/// This function copies the branches of the original exactly, with the tolerances in the same tests:
///
/// 1. The bias, if the two s values are on the same side of `-R` and some node has a bias.
/// 2. Mode 3: the worst depths, the draggable index, then the standard keys.
/// 3. Modes 1 and 2: the standard keys: the key with `A`, the midstar rule, then the rank.
/// 4. Mode 0: the worst depths, the draggable index, the own depths, the key with `L`, the s value of two
///    type-22 nodes with `A`, then the rank.
/// 5. Modes 4 and 5: the effective depths, the own depths, the key with `L`, the s index with `A`, then the rank.
#[must_use]
pub fn level_1_sort_criterion<N, S: Level1Nodes<N> + ?Sized>(
    ctx: &Level1Context,
    nodes: &S,
    a: &Level1Entry<N>,
    b: &Level1Entry<N>,
) -> bool {
    let (na, nb) = (&a.node, &b.node);
    let mode = ctx.mode;
    let localised = mode == 4 || mode == 5;
    // v9 of the original: true for the modes 0, 4, and 5.
    let depth_mode = mode == 0 || localised;

    // 1. The bias.
    let limit = -ctx.relative;
    let same_side = (limit > nodes.s_value(nb)) == (limit > nodes.s_value(na));
    if same_side && ctx.bias_count > 0 {
        let compare = b.bias.compare(&a.bias, ctx.linear);
        if compare != 0 {
            return compare == 1;
        }
    }

    if mode == 3 {
        // 2. Mode 3: the worst depths. A node with a singular s index gets the larger depth plus 1.
        let (mut db, mut da) = (nodes.worst_depth(nb), nodes.worst_depth(na));
        let larger = db.max(da) + 1;
        if ctx.angular > nodes.s_value(nb) {
            db = larger;
        }
        if ctx.angular > nodes.s_value(na) {
            da = larger;
        }
        if db == -1 {
            if da != -1 {
                return true;
            }
        } else if da == -1 {
            return false;
        }
        let (gb, ga) = (nodes.draggable_index(nb), nodes.draggable_index(na));
        if gb != ga {
            return gb <= ga;
        }
        if db != da {
            return db < da;
        }
        return final_keys(ctx, nodes, a, b, depth_mode);
    }

    if localised {
        // 5. Modes 4 and 5: the effective depths of the heap objects.
        let (eb, ea) = (b.depth, a.depth);
        if ea == -1 && eb != -1 {
            return true;
        }
        if eb == -1 && ea != -1 {
            return false;
        }
        if eb != ea {
            return eb < ea;
        }
        return final_keys(ctx, nodes, a, b, depth_mode);
    }

    if !depth_mode {
        // 3. Modes 1 and 2.
        return standard_keys(ctx, nodes, a, b);
    }

    // 4. Mode 0: the worst depths and the draggable index.
    let (db, da) = (nodes.worst_depth(nb), nodes.worst_depth(na));
    if da == -1 && db != -1 {
        return true;
    }
    if db == -1 && da != -1 {
        return false;
    }
    let (gb, ga) = (nodes.draggable_index(nb), nodes.draggable_index(na));
    if gb != ga {
        return gb > ga;
    }
    if db != da {
        return db < da;
    }
    own_depth_keys(ctx, nodes, a, b, false)
}

/// `LABEL_41` of the original: the keys after the depths. The localised modes use the own depths and the
/// s index of the heap object, mode 0 uses the own depths and the s value of the node, and the other modes
/// use the standard keys.
fn final_keys<N, S: Level1Nodes<N> + ?Sized>(
    ctx: &Level1Context,
    nodes: &S,
    a: &Level1Entry<N>,
    b: &Level1Entry<N>,
    depth_mode: bool,
) -> bool {
    if ctx.mode == 4 || ctx.mode == 5 {
        own_depth_keys(ctx, nodes, a, b, true)
    } else if depth_mode {
        own_depth_keys(ctx, nodes, a, b, false)
    } else {
        standard_keys(ctx, nodes, a, b)
    }
}

/// `LABEL_10` of the original: the standard keys of the modes 1, 2, and 3.
fn standard_keys<N, S: Level1Nodes<N> + ?Sized>(
    ctx: &Level1Context,
    nodes: &S,
    a: &Level1Entry<N>,
    b: &Level1Entry<N>,
) -> bool {
    if ctx.angular <= (b.key - a.key).abs() {
        return b.key > a.key;
    }
    if ctx.midstar_count > 0 {
        if b.midstar_cen > 0 && b.midstar_end == 0 && a.midstar_end > 0 {
            return true;
        }
        if a.midstar_cen > 0 && a.midstar_end == 0 && b.midstar_end > 0 {
            return false;
        }
    }
    nodes.relative_rank(&b.node, &a.node) == 1
}

/// `LABEL_22` (localised) and `LABEL_43` (mode 0) of the original: the own depths, the key, and an s value.
fn own_depth_keys<N, S: Level1Nodes<N> + ?Sized>(
    ctx: &Level1Context,
    nodes: &S,
    a: &Level1Entry<N>,
    b: &Level1Entry<N>,
    localised: bool,
) -> bool {
    let (na, nb) = (&a.node, &b.node);
    let rank = || nodes.relative_rank(nb, na) == 1;
    let (ob, oa) = (nodes.own_depth(nb), nodes.own_depth(na));
    if ob == -1 {
        if oa != -1 {
            return false;
        }
        // Both have no own depth: the localised modes compare the s index of the heap objects, and mode 0
        // compares the keys, each with A.
        let (vb, va) = if localised {
            (b.s_index, a.s_index)
        } else {
            (b.key, a.key)
        };
        if ctx.angular <= (vb - va).abs() {
            return vb > va;
        }
        return rank();
    }
    if oa == -1 {
        return true;
    }
    if ctx.linear <= (b.key - a.key).abs() {
        return a.key > b.key;
    }
    let (sb, sa) = if localised {
        (b.s_index, a.s_index)
    } else {
        let chain = GeometryKind::CHAIN;
        if nodes.geometry_kind(nb) != chain || nodes.geometry_kind(na) != chain {
            return rank();
        }
        (nodes.s_value(nb), nodes.s_value(na))
    };
    if ctx.angular <= (sb - sa).abs() {
        return sb > sa;
    }
    rank()
}

/// Return the worst depth: `worst_depth` (0x62d7d0). O(n).
///
/// The result is the largest of the own depth of the node (+272) and the own depths of the nodes that
/// `get_what_will_be_resolved` (slot 172) gives. The original compares them as signed integers, thus a depth
/// beats -1.
#[must_use]
pub fn worst_depth(own_depth: i32, resolved_with: impl IntoIterator<Item = i32>) -> i32 {
    resolved_with.into_iter().fold(own_depth, i32::max)
}

/// One of the first three bonds that `draggable_index` reads.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum DragBond {
    /// A bond of the dimension type 48, `MIDSTAR_CEN`
    MidstarCentre,
    /// A bond of the dimension type 47, `MIDSTAR_END`
    MidstarEnd,
    /// A bond to another geometry
    Partner {
        /// The type of the partner geometry has a bit of [`crate::resolve::rank::NOT_RANKED_MASK`]
        not_ranked: bool,
        /// The alias of the partner geometry (slot 3)
        alias: GeometryKind,
        /// `DCM2_h_node::would_be_to_circle_centre(bond, node)`
        to_circle_centre: bool,
    },
}

/// The draggable index of a node from its first three bonds: `DCM2_g_node::draggable_index` (0x5eec70). O(1).
///
/// The original reads these bonds only for the resolvable types 8 and 9 (the bonds of a symmetric pair) and
/// 6 (the active bonds of a set with a variable radius). For all other nodes, give an empty slice: the result
/// is 1. With 2 bonds or fewer, the result is also 1.
///
/// The original makes a 6-bit pattern from the three bonds `k = 0, 1, 2`:
///
/// - bit `2 - k`: the alias of the partner (0 for a point, 1 for a line). A MIDSTAR_CEN bond sets it to 1.
/// - bit `3 + k`: a bond to the centre of a circle. Midstar bonds set it when the node is a circle.
///
/// A partner of a type that ranks after all others, or with an alias above 1, gives 1. The pattern then
/// selects -5, 0, -3, or 1 with three masks.
#[must_use]
pub fn draggable_index(node_kind: GeometryKind, bonds: &[DragBond]) -> i32 {
    let Some(first_three) = bonds.get(..3) else {
        return 1;
    };
    let circle = node_kind == GeometryKind::CIRCLE || node_kind == GeometryKind::FIXED_RADIUS_CIRCLE;
    let mut pattern: u32 = 0;
    for (k, bond) in (0_u32..).zip(first_three) {
        let centre_bit = 8_u32 << k;
        match *bond {
            DragBond::MidstarCentre => {
                pattern += 1 << (2 - k);
                if circle {
                    pattern += centre_bit;
                }
            }
            DragBond::MidstarEnd => {
                if circle {
                    pattern += centre_bit;
                }
            }
            DragBond::Partner {
                not_ranked,
                alias,
                to_circle_centre,
            } => {
                let Ok(alias) = u32::try_from(alias.0) else {
                    return 1;
                };
                if not_ranked || alias > 1 {
                    return 1;
                }
                pattern += alias << (2 - k);
                if to_circle_centre {
                    pattern += centre_bit;
                }
            }
        }
    }
    if pattern > 39 {
        return 1;
    }
    let bit = 1_u64 << pattern;
    if bit & 0x14_0012_0600 != 0 {
        -5
    } else if bit & 0x2_0004_1000 != 0 {
        0
    } else if bit & 0x80_0080_8000 != 0 {
        -3
    } else {
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::resolve::bias::BiasKind;

    #[test]
    fn worst_depth_is_the_signed_maximum() {
        assert_eq!(worst_depth(-1, []), -1);
        assert_eq!(worst_depth(-1, [3, -1, 2]), 3);
        assert_eq!(worst_depth(5, [3]), 5);
    }

    #[test]
    fn draggable_index_follows_the_masks() {
        let point = DragBond::Partner {
            not_ranked: false,
            alias: GeometryKind::POINT,
            to_circle_centre: false,
        };
        let line = DragBond::Partner {
            not_ranked: false,
            alias: GeometryKind::LINE,
            to_circle_centre: false,
        };
        let centre = DragBond::Partner {
            not_ranked: false,
            alias: GeometryKind::POINT,
            to_circle_centre: true,
        };
        // Fewer than three bonds, or no bonds: 1.
        assert_eq!(draggable_index(GeometryKind::POINT, &[point, point]), 1);
        assert_eq!(draggable_index(GeometryKind::POINT, &[]), 1);
        // Pattern 0 (three points): bit 0 is in no mask.
        assert_eq!(draggable_index(GeometryKind::POINT, &[point, point, point]), 1);
        // Pattern 9 = 8 (centre of bond 0) + 1 (line at bond 2): -5.
        assert_eq!(draggable_index(GeometryKind::POINT, &[centre, point, line]), -5);
        // Pattern 12 = 8 + 4: a centre bond 0 that is also a line: 0.
        let line_centre = DragBond::Partner {
            not_ranked: false,
            alias: GeometryKind::LINE,
            to_circle_centre: true,
        };
        assert_eq!(draggable_index(GeometryKind::POINT, &[line_centre, point, point]), 0);
        // Pattern 15 = 8 + 4 + 2 + 1: -3.
        assert_eq!(draggable_index(GeometryKind::POINT, &[line_centre, line, line]), -3);
        // A partner with an alias above 1, or of a type that ranks last: 1.
        let circle = DragBond::Partner {
            not_ranked: false,
            alias: GeometryKind::ELLIPSE,
            to_circle_centre: false,
        };
        assert_eq!(draggable_index(GeometryKind::POINT, &[centre, point, circle]), 1);
        // Midstar bonds on a circle set the centre bits:
        // 8 (centre bit of bond 0) + 2 (MIDSTAR_CEN at bond 1) + 16 (centre bit of bond 1) = 26, in no mask.
        let midstar_bonds = [DragBond::MidstarEnd, DragBond::MidstarCentre, point];
        assert_eq!(draggable_index(GeometryKind::CIRCLE, &midstar_bonds), 1);
        // On a point, only the MIDSTAR_CEN bit stays: pattern 2, in no mask.
        assert_eq!(draggable_index(GeometryKind::POINT, &midstar_bonds), 1);
        // Pattern 10 = 8 + 2: the centre bit of bond 0 and a line at bond 1: -5.
        assert_eq!(draggable_index(GeometryKind::POINT, &[centre, line, point]), -5);
    }

    /// A test node: the values that the comparison reads.
    #[derive(Clone, Copy, Debug, PartialEq)]
    struct Node {
        name: i32,
        s: f64,
        own_depth: i32,
        worst_depth: i32,
        draggable: i32,
        kind: GeometryKind,
    }

    struct Nodes;

    impl Level1Nodes<Node> for Nodes {
        fn s_value(&self, n: &Node) -> f64 {
            n.s
        }
        fn own_depth(&self, n: &Node) -> i32 {
            n.own_depth
        }
        fn worst_depth(&self, n: &Node) -> i32 {
            n.worst_depth
        }
        fn draggable_index(&self, n: &Node) -> i32 {
            n.draggable
        }
        fn geometry_kind(&self, n: &Node) -> GeometryKind {
            n.kind
        }
        /// The test rank: the node with the smaller name is better.
        fn relative_rank(&self, n: &Node, other: &Node) -> i32 {
            if n.name < other.name { 1 } else { -1 }
        }
    }

    fn node(name: i32) -> Node {
        Node {
            name,
            s: 0.5,
            own_depth: -1,
            worst_depth: -1,
            draggable: 0,
            kind: GeometryKind::POINT,
        }
    }

    fn entry(n: Node, key: f64) -> Level1Entry<Node> {
        Level1Entry::new(
            n,
            key,
            false,
            0.0,
            ResolveBias::default(),
            n.own_depth,
            n.s,
            key,
            (0, 0),
        )
    }

    fn ctx(mode: i32) -> Level1Context {
        Level1Context {
            mode,
            linear: 1.0e-8,
            angular: 1.0e-11,
            relative: 2.2e-15,
            bias_count: 0,
            midstar_count: 0,
        }
    }

    #[test]
    fn mode_1_prefers_the_larger_key_then_the_rank() {
        let c = ctx(1);
        let (a, b) = (entry(node(1), 0.3), entry(node(2), 0.7));
        assert!(level_1_sort_criterion(&c, &Nodes, &a, &b));
        assert!(!level_1_sort_criterion(&c, &Nodes, &b, &a));
        // Equal keys within A: the rank decides. Node 1 has the better rank.
        let (a, b) = (entry(node(1), 0.5), entry(node(2), 0.5 + 1.0e-12));
        assert!(!level_1_sort_criterion(&c, &Nodes, &a, &b));
        assert!(level_1_sort_criterion(&c, &Nodes, &b, &a));
    }

    #[test]
    fn the_bias_comes_first_when_a_node_has_a_bias() {
        let mut c = ctx(1);
        c.bias_count = 1;
        let mut a = entry(node(1), 0.9);
        let b = entry(node(2), 0.1);
        a.bias = ResolveBias {
            kind: BiasKind::DONT_CHANGE,
            weight: 0.0,
        };
        // b has kind 1 and a has kind 2: b is better, also with the smaller key.
        assert!(level_1_sort_criterion(&c, &Nodes, &a, &b));
        // Without a bias count, the key decides.
        c.bias_count = 0;
        assert!(!level_1_sort_criterion(&c, &Nodes, &a, &b));
    }

    #[test]
    fn the_midstar_rule_of_mode_1() {
        let mut c = ctx(1);
        c.midstar_count = 1;
        let mut a = entry(node(1), 0.5);
        let mut b = entry(node(2), 0.5);
        b.midstar_cen = 1;
        a.midstar_end = 1;
        assert!(level_1_sort_criterion(&c, &Nodes, &a, &b));
        assert!(!level_1_sort_criterion(&c, &Nodes, &b, &a));
    }

    #[test]
    fn mode_3_prefers_no_depth_then_the_smaller_draggable_index() {
        let c = ctx(3);
        let mut na = node(1);
        let mut nb = node(2);
        na.worst_depth = 4;
        assert!(level_1_sort_criterion(&c, &Nodes, &entry(na, 0.5), &entry(nb, 0.5)));
        nb.worst_depth = 4;
        na.draggable = 3;
        nb.draggable = 2;
        assert!(level_1_sort_criterion(&c, &Nodes, &entry(na, 0.5), &entry(nb, 0.5)));
        // A singular s value gives the larger depth plus 1.
        nb.draggable = 3;
        nb.s = 0.0;
        assert!(!level_1_sort_criterion(&c, &Nodes, &entry(na, 0.5), &entry(nb, 0.5)));
    }

    #[test]
    fn mode_0_prefers_a_depth_and_the_larger_draggable_index() {
        let c = ctx(0);
        let mut na = node(1);
        let mut nb = node(2);
        nb.worst_depth = 2;
        assert!(level_1_sort_criterion(&c, &Nodes, &entry(na, 0.5), &entry(nb, 0.5)));
        na.worst_depth = 2;
        nb.draggable = 5;
        assert!(level_1_sort_criterion(&c, &Nodes, &entry(na, 0.5), &entry(nb, 0.5)));
    }

    #[test]
    fn mode_0_own_depths_then_the_smaller_key_with_l() {
        let c = ctx(0);
        let mut na = node(1);
        let mut nb = node(2);
        na.own_depth = 1;
        nb.own_depth = 1;
        assert!(level_1_sort_criterion(&c, &Nodes, &entry(na, 0.7), &entry(nb, 0.3)));
        assert!(!level_1_sort_criterion(&c, &Nodes, &entry(na, 0.3), &entry(nb, 0.7)));
        // A node without an own depth loses against a node with one.
        nb.own_depth = -1;
        assert!(!level_1_sort_criterion(&c, &Nodes, &entry(na, 0.7), &entry(nb, 0.3)));
    }

    #[test]
    fn mode_0_compares_the_s_value_of_two_chains() {
        let c = ctx(0);
        let mut na = Node {
            own_depth: 1,
            kind: GeometryKind::CHAIN,
            s: 0.2,
            ..node(1)
        };
        let nb = Node {
            own_depth: 1,
            kind: GeometryKind::CHAIN,
            s: 0.6,
            ..node(2)
        };
        assert!(level_1_sort_criterion(&c, &Nodes, &entry(na, 0.5), &entry(nb, 0.5)));
        na.kind = GeometryKind::POINT;
        // Not two chains: the rank decides, and node 1 has the better rank.
        assert!(!level_1_sort_criterion(&c, &Nodes, &entry(na, 0.5), &entry(nb, 0.5)));
    }

    #[test]
    fn modes_4_and_5_use_the_effective_depth_then_the_s_index_of_the_entry() {
        for mode in [4, 5] {
            let c = ctx(mode);
            let mut a = entry(
                Node {
                    own_depth: 1,
                    ..node(1)
                },
                0.5,
            );
            let mut b = entry(
                Node {
                    own_depth: 1,
                    ..node(2)
                },
                0.5,
            );
            a.depth = 3;
            b.depth = 2;
            assert!(level_1_sort_criterion(&c, &Nodes, &a, &b));
            b.depth = 3;
            a.s_index = 0.1;
            b.s_index = 0.9;
            assert!(level_1_sort_criterion(&c, &Nodes, &a, &b));
        }
    }
}
