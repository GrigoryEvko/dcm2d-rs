//! `DCM2_identical_pattern_diamonds(unknown_list, patterned)` (0x7dfe80, decompiled line 1226 of
//! `prune_overconstrained`): two pattern nodes that a pair of points makes identical (task B.4).
//!
//! The port has the paths that `gdb` measured in `x2_comsol_pattern`. Of the 29 calls, 9 have more than one PATTERNED
//! constraint, and each one gives 0:
//!
//! - Each call has one circular pattern node or none, thus `imply_pattern_node_coincidences` has no call.
//! - `DCM2_patterns_can_be_identical` gives 1 only for the user linear pattern g54 with an internal pattern node of a
//!   directed distance. Each internal freedom of the value of a pattern node (the type 27) exists, and
//!   `DCM2_internal_freedom::can_be_merged` gives 1. No r node of a pattern node is rigid or has a variable.
//! - The tree (with the filter `only_points`) of an internal pattern node of a directed distance is empty, or no point
//!   of it is in the tree of g54. Thus `replace_by` (slot 374) has no call.
//!
//! Each branch that the scenario does not reach is a named panic. The rule makes no constraint in the port, thus its
//! result is always `false`.

use dcm_frustum::app::Application;

use super::super::nodes::GNode;
use super::super::type_classes::{FcState, InternalFreedom};
use super::super::{Partition, System};
use super::tree::{PatternTree, only_points};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;

/// The dimension type of the internal freedom that `DCM2_patterns_can_be_identical` (0x79e120) reads: the argument
/// `PATT2D_EXT|0x1` (27, `PATTERN_VALUE`) of `DCM2_g_node::internal_freedom` (0x6608c0). Measured with `gdb`: `esi` is
/// 0x1b in each call.
const PATTERN_VALUE: i32 = 27;

/// `DCM_ALIGNMENT_ANTI_ALIGN` (3): the result of `relative_alignment` (0x3b9700) and of
/// `measured_parallel_alignment` (0xb800f0) that stops the test of two directed pattern nodes.
const ANTI_ALIGN: i32 = 3;

/// The flags of `r_node_data_overdefines_pattern` (0x79dcc0) that the two calls of
/// `DCM2_patterns_can_be_identical` share: the bytes v8 and v9. The port has no value v10, because a rigid r node is a
/// named panic.
#[derive(Clone, Copy, Debug, Default)]
struct OverdefineState {
    /// The byte a2: an r node with no rigid bit
    free: bool,
    /// The byte a3: a rigid r node with its value
    valued: bool,
}

impl<F: Application> System<F> {
    /// `DCM2_identical_pattern_diamonds(unknown_list, patterned)` (0x7dfe80). The result is `true` if the rule made
    /// two pattern nodes identical, which the port does not do. O(l²·(n + b) + c²) for the l linear and c circular
    /// pattern nodes of `unknown_list`, and the nodes and bonds of their trees.
    ///
    /// 1. With the count 1 or less of the PATTERNED constraints (global data +80), the result is `false`.
    /// 2. The circular (17) and the linear (16) pattern nodes of `unknown_list` go into two vectors, from the head.
    /// 3. Each pair (i < j) of two circular pattern nodes gets `imply_pattern_node_coincidences`.
    /// 4. For each pair (P, Q) of two linear pattern nodes with i < j, in this sequence, if
    ///    [`Self::patterns_can_be_identical`] is true: the tree A of P and the tree B of Q, with the filter
    ///    [`only_points`] ([`Self::pattern_tree_with`]). Then [`Self::identical_pattern_pair`].
    ///
    /// # Panics
    ///
    /// For two circular pattern nodes, and in the branches of [`Self::identical_pattern_pair`] and of
    /// [`Self::patterns_can_be_identical`] that no scenario reaches (task B.4).
    pub(crate) fn identical_pattern_diamonds(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.patterned <= 1 {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        let of_kind = |kind: GeometryKind| -> Vec<Id<GNode>> {
            nodes
                .iter()
                .copied()
                .filter(|&g| self.geometry(g).kind == kind)
                .collect()
        };
        let circular = of_kind(GeometryKind::CIRCULAR_PATTERN);
        assert!(
            circular.len() <= 1,
            "imply_pattern_node_coincidences of two circular pattern nodes in DCM2_identical_pattern_diamonds \
             (0x7dfe80) comes with task B.4"
        );
        let linear = of_kind(GeometryKind::LINEAR_PATTERN);
        for (i, &a) in linear.iter().enumerate() {
            for &b in &linear[i + 1..] {
                if !self.patterns_can_be_identical(p, a, b) {
                    continue;
                }
                let first = self.pattern_tree_with(a, Some(only_points));
                let second = self.pattern_tree_with(b, Some(only_points));
                self.identical_pattern_pair(&first, &second);
            }
        }
        false
    }

    /// The walk of the two trees of one pair in `DCM2_identical_pattern_diamonds` (decompiled lines 337 to 419). O(a²)
    /// for the a nodes of the tree `first`.
    ///
    /// The walk takes each node X of `first` from the head that is a point and that `second` contains
    /// ([`PatternTree::contains`]). Then for each node Y after X in `first` that is a point: the multiplier m1 from X to
    /// Y in `first` (`mult(&ix, &iy, &m1, null)`, 0x7fe430, which reads the two nodes and not the hash table) and the
    /// multiplier m2 from X to Y in `second` ([`PatternTree::mult`]). With m1 = m2 or m1 = −m2, slot 374 of the second pattern node (`replace_by(P, ±1, null)`)
    /// can make the two pattern nodes identical.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the tree of an internal pattern node of a directed distance is
    /// empty, or no point of it is in the tree of g54 (for example the points g149 and g38 of the tree of g148).
    ///
    /// # Panics
    ///
    /// For a point X that `second` contains: the multipliers and slot 374 come with task B.4.
    fn identical_pattern_pair(&self, first: &PatternTree, second: &PatternTree) {
        for node in &first.nodes {
            if self.geometry(node.g).kind != GeometryKind::POINT {
                continue;
            }
            assert!(
                !second.contains(self.g_nodes[node.g].identity_class),
                "the multipliers and replace_by (slot 374) of two identical pattern nodes in \
                 DCM2_identical_pattern_diamonds (0x7dfe80) come with task B.4"
            );
        }
    }

    /// `DCM2_patterns_can_be_identical(P, Q, null)` (0x7a02c0) with its part 0x79e120: `true` for one node, else the
    /// tests of the part. O(r) for the r radius bonds of the two nodes.
    ///
    /// 1. If P has an internal freedom of the type 27 in the active tt (`DCM2_g_node::internal_freedom`, 0x6608c0),
    ///    `DCM2_internal_freedom::can_be_merged` of the two internal freedoms ([`Self::internal_freedoms_can_be_merged`])
    ///    must be true.
    /// 2. For a directed P (`DCM2_g_node::directed`, 0x591320): `relative_alignment(P, Q)` (0x3b9700) must not be
    ///    ANTI_ALIGN, and `measured_parallel_alignment` (0xb800f0) of the directions of the two geometries (slot 172,
    ///    `direction(true, true)`) must not be ANTI_ALIGN. That function gives ANTI_ALIGN if the dot product is 0 or
    ///    less (`comisd` with `jbe`, thus a NaN gives ALIGN).
    /// 3. `r_node_data_overdefines_pattern` (0x79dcc0) of Q and then of P, with the same flags, must give `false`.
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: each P and Q has its internal freedom, and `can_be_merged` gives 1.
    /// `relative_alignment` gives 0 or 5, and the alignment of the directions decides: g75 and g72 give ANTI_ALIGN, and
    /// g72 and g54 give ALIGN.
    ///
    /// # Panics
    ///
    /// For types tables that are not complete (`TypeClasses::assert_complete`), for an internal freedom of P with no
    /// internal freedom of Q (the original reads null), for an error of the alignment table, and as the called
    /// functions (task B.4).
    pub(crate) fn patterns_can_be_identical(&self, p: Id<Partition>, a: Id<GNode>, b: Id<GNode>) -> bool {
        if a == b {
            return true;
        }
        let tt = self.active_tt(p);
        self.type_classes
            .assert_complete(p, tt, "DCM2_patterns_can_be_identical (0x79e120)");
        if let Some(fa) = self.internal_freedom_of(a, PATTERN_VALUE, tt) {
            let fb = self.internal_freedom_of(b, PATTERN_VALUE, tt).unwrap_or_else(|| {
                panic!(
                    "DCM2_internal_freedom::can_be_merged (0x65ebc0) with no internal freedom of the second pattern node \
                     in DCM2_patterns_can_be_identical (0x79e120) comes with task B.4"
                )
            });
            let freedoms = &self.type_classes.freedoms;
            if !internal_freedoms_can_be_merged(&freedoms[fa], &freedoms[fb]) {
                return false;
            }
        }
        if self.directed(a) {
            let relative = self
                .relative_alignment(p, tt, a, b)
                .unwrap_or_else(|e| panic!("DCM2_patterns_can_be_identical (0x79e120) stops at {e} (task B.4)"));
            if relative == ANTI_ALIGN {
                return false;
            }
            let view = self.bond_globals().view;
            let da = self.bond_geometry(a).pattern_direction(&view, true, true);
            let db = self.bond_geometry(b).pattern_direction(&view, true, true);
            if measured_parallel_alignment(da, db) == ANTI_ALIGN {
                return false;
            }
        }
        let mut state = OverdefineState::default();
        if self.r_node_data_overdefines_pattern(b, &mut state) {
            return false;
        }
        !self.r_node_data_overdefines_pattern(a, &mut state)
    }

    /// `r_node_data_overdefines_pattern(P, &a2, &a3, &a4, null)` (0x79dcc0): `true` if the r nodes of the pattern node
    /// `g` and the r nodes of a previous call with the same `state` give the value of the pattern two times. O(r) for
    /// the r radius bonds of `g`.
    ///
    /// The walk reads the radius bond list (+176) from the head until the first passive bond (+52 is 1). For each r
    /// node with no variable (+128, which an r node of the port does not have): if a2 is set, the result is `true`.
    /// An r node with no rigid bit (+232 bit 0) sets a2, and then the result is `true` if a3 is set. A rigid r node
    /// sets a3 with its value (slot 95), or compares its value with the value of a3 (slot 372, `equal_values`).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: g54 has no radius bond list, and each internal pattern node of a
    /// directed distance has one active r node with no rigid bit and no variable. Thus a2 becomes 1, and the result of
    /// the second node of a pair with such an r node is `true` if the first one set a2.
    ///
    /// # Panics
    ///
    /// For a rigid r node: slot 95 and slot 372 come with task B.4.
    fn r_node_data_overdefines_pattern(&self, g: Id<GNode>, state: &mut OverdefineState) -> bool {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return false;
        };
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
            let bond = &self.radius_bonds[h];
            if bond.passive {
                return false;
            }
            if state.free {
                return true;
            }
            assert!(
                !self.r_nodes[bond.r_node].rigid,
                "the value (slot 95) of a rigid r node in r_node_data_overdefines_pattern (0x79dcc0) comes with task B.4"
            );
            state.free = true;
            if state.valued {
                return true;
            }
        }
        false
    }
}

/// `DCM2_internal_freedom::can_be_merged(a1)` (0x65ebc0): `DCM2_constrained_value::can_be_merged` (0x303e80) of the
/// two constrained values (+72). O(1).
///
/// The scalar types (+64 of the value, which the constructor 0x303850 writes, and +208 of the internal freedom) must
/// be equal. Then the states (+32 of the value) decide: `DCM2_merge_fcs` (0x330650, [`FcState::merge`]) must not give
/// the state 5 (contradicted). The states (2, 2) and (3, 3) compare the values.
///
/// # Panics
///
/// For the states (2, 2) and (3, 3): the port does not keep the value of an internal freedom (task B.4).
pub(crate) fn internal_freedoms_can_be_merged(a: &InternalFreedom, b: &InternalFreedom) -> bool {
    if a.scalar != b.scalar {
        return false;
    }
    assert!(
        !matches!(
            (a.state, b.state),
            (FcState::Defined, FcState::Defined) | (FcState::Fixed, FcState::Fixed)
        ),
        "the compare of two values of DCM2_constrained_value::can_be_merged (0x303e80) comes with task B.4"
    );
    a.state.merge(b.state) != FcState::Contradicted
}

/// `DCM2_vec_2d::measured_parallel_alignment(a1)` (0xb800f0): 3 (ANTI_ALIGN) if `a · b` (`D3U_vec2::operator%`) is 0
/// or less, else 2 (ALIGN). A NaN gives 2. O(1).
fn measured_parallel_alignment(a: d3u::geom::Vec2, b: d3u::geom::Vec2) -> i32 {
    2 + i32::from(a.dot(b) <= 0.0)
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::super::prune_guards::tests::points;
    use super::super::tree::tests::with_classes;
    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of [`points`] with a second linear pattern node of the reference `line` (the application pointer
    /// 11), and the count 2 of the PATTERNED constraints. The result gives the nodes 1 to 3, the first pattern node,
    /// and the second pattern node.
    fn two_patterns(line: Shape) -> (System<TestApp>, Vec<Id<GNode>>) {
        let (mut s, mut g, _) = points();
        s.app.shapes.insert(12, line);
        let reference = s.add_g(AppPtr::from_addr(12)).expect("the second reference");
        let second = s
            .add_pattern(AppPtr::from_addr(11), reference)
            .expect("a second linear pattern");
        g.push(second);
        let main = s.main;
        s.partitions[main].global_data.patterned = 2;
        (s, g)
    }

    #[test]
    fn two_linear_patterns_with_no_common_point_give_false() {
        let (s, g) = two_patterns(Shape::Line([0.0, 1.0], [1.0, 0.0]));
        assert!(s.patterns_can_be_identical(s.main, g[4], g[3]));
        assert!(s.patterns_can_be_identical(s.main, g[3], g[3]), "one node");
        assert!(!s.identical_pattern_diamonds(s.main));
    }

    #[test]
    fn the_rule_gives_false_at_once_with_one_patterned_constraint() {
        let (mut s, _) = two_patterns(Shape::Line([0.0, 1.0], [1.0, 0.0]));
        let main = s.main;
        s.partitions[main].global_data.patterned = 1;
        assert!(!s.identical_pattern_diamonds(main));
    }

    #[test]
    fn two_anti_aligned_patterns_cannot_be_identical() {
        let (s, g) = two_patterns(Shape::Line([0.0, 1.0], [-1.0, 0.0]));
        assert!(!s.patterns_can_be_identical(s.main, g[4], g[3]));
    }

    #[test]
    fn two_free_pattern_values_overdefine_the_pair() {
        let (mut s, g) = two_patterns(Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.dimensions.insert(21, (DType::PatternValue, 1.5));
        s.app.dimensions.insert(22, (DType::PatternValue, 2.5));
        s.add_r(AppPtr::from_addr(21), g[3])
            .expect("the step of the first pattern");
        assert!(s.patterns_can_be_identical(s.main, g[4], g[3]), "one value");
        s.add_r(AppPtr::from_addr(22), g[4])
            .expect("the step of the second pattern");
        assert!(!s.patterns_can_be_identical(s.main, g[4], g[3]), "two values");
    }

    #[test]
    #[should_panic(
        expected = "replace_by (slot 374) of two identical pattern nodes in DCM2_identical_pattern_diamonds"
    )]
    fn a_common_point_of_the_two_trees_stops_at_replace_by() {
        let (mut s, g) = two_patterns(Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.dimensions.insert(23, (DType::Patterned, 0.0));
        s.app.multipliers.insert(23, 1);
        let d = s
            .add_d3(AppPtr::from_addr(23), g[1], g[2], g[4])
            .expect("a patterned dimension of the second pattern");
        s.prepare_patterned_for_resolve(d, true);
        with_classes(&mut s, &g);
        s.identical_pattern_diamonds(s.main);
    }

    #[test]
    fn the_alignment_of_two_directions_is_anti_align_for_a_dot_product_of_0_or_less() {
        let x = Vec2::new(1.0, 0.0);
        assert_eq!(measured_parallel_alignment(x, x), 2);
        assert_eq!(measured_parallel_alignment(x, Vec2::new(-1.0, 0.0)), 3);
        assert_eq!(measured_parallel_alignment(x, Vec2::new(0.0, 1.0)), 3);
        assert_eq!(measured_parallel_alignment(x, Vec2::new(f64::NAN, 0.0)), 2);
    }
}
