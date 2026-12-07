//! `DCM2_imply_collapsed_linear_pattern(system)` (0x7e1c30, decompiled line 837 of `prune_overconstrained`, 0x644410):
//! a linear pattern whose patterned points are COINCIDENT to lines of one perpendicular direction class collapses, and
//! `DCM2_pattern_node::collapse` (0x7a4680), which also the closed circular patterns call.
//!
//! Measured with `gdb` in the `matrix` seed 748 (task C.1mf): in the first prune, the static
//! `imply_collapsed_linear_pattern` (0x7c6f70) runs three times with one linear pattern and the same classes, and the
//! third call gives `collapse(null)`. The pattern has 5 active bonds and no zero r node: the collapse makes the
//! PATTERN_VALUE r node of the value 0, three IDENTICAL d nodes, and prunes the four star d nodes of the type 42 with the
//! status 14. The same acts occur in the prunes 6, 9, and later.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;
use crate::system::nodes::{GNode, RNode, VNode};
use crate::system::patterns::{map_into_range, only_points};
use crate::system::type_classes::{ClassFlavour, FcState, GComp, TypeClass};
use crate::system::{Partition, System};

/// The type 42: a star d node of a pattern star.
const PATTERN_STAR_D: ConstraintKind = ConstraintKind(42);
/// The index of the types table of the mask 9 (the linear patterns): [`GComp::index`] of 9
const PATTERN_TABLE: usize = 12;
/// The dimension type PATTERN_VALUE (`PATT2D_EXT|0x1`) of the internal freedom and of the zero r node
const PATTERN_VALUE: i32 = 27;
/// The rigidity `DCM_DIMENSION_RIGID` of the `DCM2_dimension` of the zero r node
const RIGID: i32 = 1;

impl<F: Application> System<F> {
    /// `DCM2_imply_collapsed_linear_pattern(system)` (0x7e1c30) of the partition `p`. The result is `true` if a
    /// pattern collapses. O(k · m · t²) for k classes with m members and t nodes of a pattern tree.
    ///
    /// The rule acts only with [`Self::use_type_classes`]. For each class C of the types table of the mask 9 of the
    /// active tt, from the head:
    ///
    /// 1. C must not be empty or contradicted (the state 5). P is the class of the first member of C for the
    ///    component 1 (`DCM2_type_class::type_class(1)`), and R its perpendicular class (slot 30,
    ///    `DCM2_dir_type_class::perpendicular_class`, +120). R must exist.
    /// 2. Slot 38 of C (`DCM2_pos_type_class::internal_fc_state(27)`, 0xb31050: the state of the PATTERN_VALUE internal
    ///    freedom of the first member, 0 with no freedom) must give 0. The base slot (0x7fd110) of a class that is not
    ///    a pos class skips C.
    /// 3. For each member L of C from the head: the tree `DCM2_pattern_tree(L, true, true, false, only_points)`. The
    ///    walk keeps an anchor node (first the head), which becomes each node for which `mult(node, anchor)` gives
    ///    `false`. For each node N with an anchor whose point class (`DCM2_g_node::point_class`) exists and is not
    ///    contradicted, and with a point class A of N that is not contradicted: for each node M after N while
    ///    `mult(N, M, &m)` gives `true` (the first `false` stops the walk of M), with m not 0 and a point class B of M
    ///    that is not A and not contradicted: [`Self::imply_collapsed_linear_pattern_of`] of L, R, A, and B. A `true`
    ///    result is the result of the rule, and the walk goes to the next class.
    ///
    /// # Panics
    ///
    /// For a member of C that is not a linear pattern (the original reads a null pattern node), and as
    /// [`Self::imply_collapsed_linear_pattern_of`] (also if the types tables are not complete).
    pub(crate) fn imply_collapsed_linear_pattern(&mut self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tt = self.active_tt(p);
        let Some(classes) = self
            .type_classes
            .tables
            .get(&(p, tt))
            .map(|t| t.classes[PATTERN_TABLE].clone())
        else {
            return false;
        };
        // The make of the classes keeps going after a case that the port does not have (refer to
        // `TypesTables::unported`), thus the classes of the linear patterns, of their directions, and of the points are
        // in the tables. The walk reads them with no check, and `mutual_coincident_classes` checks the tables before
        // the first read of the line classes.
        let mut result = false;
        for c in classes {
            let Some((members, r)) = self.collapsible_class(c, tt) else {
                continue;
            };
            for l in members {
                assert!(
                    self.geometry(l).kind == GeometryKind::LINEAR_PATTERN,
                    "DCM2_imply_collapsed_linear_pattern (0x7e1c30) reads the linear pattern node (slot 137) of the \
                     member {l:?} of a class of the mask 9, which is not a linear pattern"
                );
                if self.collapse_walk(p, l, r) {
                    result = true;
                    break;
                }
            }
        }
        result
    }

    /// Steps 1 and 2 of [`Self::imply_collapsed_linear_pattern`] for the class `c`: the members of C and the class R,
    /// or `None` if the rule skips C. O(1).
    fn collapsible_class(&self, c: Id<TypeClass>, tt: u8) -> Option<(Vec<Id<GNode>>, Id<TypeClass>)> {
        let class = &self.type_classes.classes[c];
        if class.members.is_empty() || class.includes_contradiction() {
            return None;
        }
        let first = class.members[0];
        let direction = self.type_classes.type_class_unchecked(first, GComp::DIRECTION, tt)?;
        let r = self.type_classes.classes[direction].perpendicular?;
        if class.flavour != ClassFlavour::Pos {
            return None;
        }
        let state = self
            .internal_freedom_of(first, PATTERN_VALUE, tt)
            .map_or(FcState::Free, |f| self.type_classes.freedoms[f].value.state);
        (state == FcState::Free).then(|| (class.members.clone(), r))
    }

    /// Step 3 of [`Self::imply_collapsed_linear_pattern`] for the linear pattern `l` and the class `r`. O(t²) for the
    /// t nodes of the tree, plus the static function.
    fn collapse_walk(&mut self, p: Id<Partition>, l: Id<GNode>, r: Id<TypeClass>) -> bool {
        let tree = self.pattern_tree_with(l, Some(only_points));
        let tt = self.active_tt(p);
        // `DCM2_g_node::point_class` (0xb37380) with no check of the tables: refer to the caller.
        let point = |s: &Self, g: Id<GNode>| s.type_classes.type_class_unchecked(g, GComp::POSITION, tt);
        let usable =
            |s: &Self, c: Option<Id<TypeClass>>| c.filter(|&c| !s.type_classes.classes[c].includes_contradiction());
        let mut anchor: Option<(usize, Option<Id<TypeClass>>)> = None;
        for i in 0..tree.len() {
            let g = tree.nodes[i].g;
            let anchored = anchor.is_some_and(|(a, _)| tree.mult_nodes(i, a, &self.g_nodes).is_some());
            if !anchored {
                anchor = Some((i, point(self, g)));
            }
            let anchor_class = anchor.and_then(|(_, c)| c);
            if usable(self, anchor_class).is_none() {
                continue;
            }
            let Some(a) = usable(self, point(self, g)) else {
                continue;
            };
            for j in i + 1..tree.len() {
                let Some(m) = tree.mult_nodes(i, j, &self.g_nodes) else {
                    break;
                };
                if m == 0 {
                    continue;
                }
                let Some(b) = usable(self, point(self, tree.nodes[j].g)) else {
                    continue;
                };
                if a != b && self.imply_collapsed_linear_pattern_of(p, l, r, a, b) {
                    return true;
                }
            }
        }
        false
    }

    /// The static `imply_collapsed_linear_pattern(system, L, R, A, B)` (0x7c6f70). The result is the result of
    /// [`Self::collapse_pattern`], or `false`. O(e) for e entries of the mutual coincidents, plus the collapse.
    ///
    /// 1. Slot 47 of A (`mutual_coincident(B, 1025, stack, true)`, [`Self::mutual_coincident_classes`]) gives the line
    ///    classes that are COINCIDENT to A and to B. An empty stack gives `false`.
    /// 2. For each entry from the top, until the first entry whose line class gives R for the component 1
    ///    (`DCM2_type_class::type_class(1)`): with `collect_constraint_loops(1)`, a `DCM2_constraint_loop`
    ///    "DCM2_imply_collapsed_linear_pattern" with the d nodes of the two bonds h1 and h2 of the entry, `add_path(G1,
    ///    G2, 1025)` of the nodes of the two bonds, `add_path(reference of L, G1, 1)`, and the d nodes of
    ///    `stack_pattern_path(Q1, Q2, L, false)` of the nodes at the other ends.
    /// 3. With such an entry: `collapse(loop)` of L. With a loop and the result `true`, the loop is complete.
    ///
    /// # Panics
    ///
    /// For an entry with no bond of A (the original reads +56 of a null bond), and as [`Self::collapse_pattern`].
    fn imply_collapsed_linear_pattern_of(
        &mut self,
        p: Id<Partition>,
        l: Id<GNode>,
        r: Id<TypeClass>,
        a: Id<TypeClass>,
        b: Id<TypeClass>,
    ) -> bool {
        let stack = self.mutual_coincident_classes(a, b, GComp::LINE, true);
        let tt = self.active_tt(p);
        let mut found = false;
        let mut looped: Option<Vec<VNode>> = None;
        for entry in stack {
            if found {
                continue;
            }
            let first = self.type_classes.classes[entry.class].members.first().copied();
            if first.and_then(|g| self.type_classes.type_class(g, GComp::DIRECTION, tt)) != Some(r) {
                continue;
            }
            found = true;
            if !self.collect_constraint_loops(p, 1) {
                continue;
            }
            let h1 = entry
                .this_bond
                .expect("the entry of DCM2_imply_collapsed_linear_pattern (0x7c6f70) has the bond of A");
            let h2 = entry.other_bond;
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let mut members = vec![VNode::D(self.bonds[h1].d_node), VNode::D(self.bonds[h2].d_node)];
            members.extend(self.equivalence_path(g1, g2, GComp::LINE).into_iter().map(VNode::D));
            let reference = self.pattern_reference(l);
            members.extend(
                self.equivalence_path(reference, g1, GComp::DIRECTION)
                    .into_iter()
                    .map(VNode::D),
            );
            let (q1, q2) = (self.other_node(h1), self.other_node(h2));
            members.extend(self.stack_pattern_path(p, q1, q2, l, false).into_iter().map(VNode::D));
            looped = Some(members);
        }
        if !found {
            return false;
        }
        let result = self.collapse_pattern(p, l, looped.as_mut());
        if result && let Some(members) = looped {
            self.partitions[p].plan.collapse_loops.push(members);
        }
        result
    }

    /// `DCM2_pattern_node::collapse(loop)` (0x7a4680) of the pattern node `pattern`. The result is `true` if the
    /// function makes a node or prunes a star d node. O(b) for the b bonds of the pattern, plus the makes.
    ///
    /// 1. With no zero r node ([`Self::zero_r_node`]): a new `DCM2_dimension(PATTERN_VALUE, 0.0, RIGID)` and its r node
    ///    on the pattern at the head of the system radius list, then `make_readout` (empty) and slot 51
    ///    ([`Self::initialise_new_r_node`]). The result is `true`, and `loop` gets the r node.
    /// 2. For each of the active bonds of the pattern (the count +16, read again after each make) from the head, with a
    ///    star d node of the type 42 whose gact A and goth B (slots 282 and 283) are not in one positive identity class
    ///    (+144): `make_constraint(A, IDENTICAL, B, system_dimension_list, …)` (0x5f12d0, [`Self::make_identical`]).
    ///    With `collect_constraint_loops(1)`, a loop "DCM2_pattern_node::collapse" with the zero r node and the new d
    ///    node. The result is `true`.
    /// 3. For each of the active bonds (the count of step 2) from the head, with the next bond read before the prune:
    ///    a d node of the type 42 gets slot 58 (`prune(14)`), and with `collect_constraint_loops(1)` a loop with the
    ///    zero r node and that d node. The result is `true`.
    /// 4. The byte +536 becomes 1 (collapsed).
    ///
    /// # Panics
    ///
    /// As the makes and the prunes.
    pub(crate) fn collapse_pattern(
        &mut self,
        p: Id<Partition>,
        pattern: Id<GNode>,
        outer: Option<&mut Vec<VNode>>,
    ) -> bool {
        let mut result = false;
        let zero = match self.zero_r_node(pattern) {
            Some(r) => r,
            None => {
                let list = self.system_radius_list(p);
                let r = self.insert_r_node(
                    list,
                    dcm_types::AppPtr::NULL,
                    pattern,
                    ConstraintKind::PATTERN_VALUE,
                    Some(0.0),
                );
                self.r_nodes[r].data.rigidity = RIGID;
                self.initialise_new_r_node(r);
                if let Some(members) = outer {
                    members.push(VNode::R(r));
                }
                result = true;
                r
            }
        };
        let system = self.partitions[p].system_dimensions;
        let mut h = self.bond_lists[self.g_nodes[pattern].bonds].head();
        let mut i = 0;
        while i < self.active_bond_count(pattern) {
            let bond = h.expect("the bond list of a pattern node has its active bonds");
            let d = self.bonds[bond].d_node;
            if self.d_nodes[d].kind == PATTERN_STAR_D {
                let (a, b) = (self.star_orig_gact(d), self.star_orig_goth(d));
                let class = self.g_nodes[a].identity_class;
                if !(class > 0 && class == self.g_nodes[b].identity_class) {
                    let made = self.make_identical(p, a, b, system);
                    if self.collect_constraint_loops(p, 1) {
                        self.partitions[p]
                            .plan
                            .collapse_loops
                            .push(vec![VNode::R(zero), VNode::D(made)]);
                    }
                    result = true;
                }
            }
            h = Some(self.next_bond(bond));
            i += 1;
        }
        let count = self.active_bond_count(pattern);
        let mut h = self.bond_lists[self.g_nodes[pattern].bonds].head();
        for _ in 0..count {
            let bond = h.expect("the bond list of a pattern node has its active bonds");
            h = Some(self.next_bond(bond));
            let d = self.bonds[bond].d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            self.prune_star_d_with(d, NodeStatus::Pruned);
            if self.collect_constraint_loops(p, 1) {
                self.partitions[p]
                    .plan
                    .collapse_loops
                    .push(vec![VNode::R(zero), VNode::D(d)]);
            }
            result = true;
        }
        if let Some(data) = self.g_nodes[pattern].pattern.as_mut() {
            data.byte_536 = true;
        }
        result
    }

    /// The active count (+16) of the bond list of `g`. O(1).
    fn active_bond_count(&self, g: Id<GNode>) -> usize {
        usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0)
    }

    /// `DCM2_pattern_node::zero_r_node()` (0x7a0610) of the pattern node `pattern`: the first r node of its radius
    /// bonds (+176, all of them, from the head) with no variable (+128), the rigid bit (+232 bit 0), and a value v
    /// (slot 95) with T > |v|: for a circular pattern (17) v in (−π, π] (`DCM2_map_into_range`) and the angular
    /// resolution T, else the linear resolution. A NaN gives no result. O(r) in the radius bonds.
    pub(crate) fn zero_r_node(&self, pattern: Id<GNode>) -> Option<Id<RNode>> {
        let list = self.g_nodes[pattern].radius_bonds?;
        let circular = self.geometry(pattern).kind == GeometryKind::CIRCULAR_PATTERN;
        crate::model::list::nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .map(|b| self.radius_bonds[b].r_node)
            .find(|&r| {
                if self.r_nodes[r].variable.is_some() || !self.r_nodes[r].rigid {
                    return false;
                }
                let mut v = self.r_solved_value(r);
                let mut tolerance = self.globals.resolutions.linear;
                if circular {
                    v = map_into_range(v, -std::f64::consts::PI, std::f64::consts::PI);
                    tolerance = self.globals.resolutions.angular;
                }
                !crate::branch::jbe(tolerance, v.abs())
            })
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::nodes::DNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A linear pattern of the line 1 with the points 2 and 3 of the PATTERNED dimension 20 (the multiplier 1), and
    /// the PATTERN_VALUE r node 21 of `step`. Return the system, the two points, and the pattern node.
    fn linear(step: f64) -> (System<TestApp>, [Id<GNode>; 2], Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([1.0, 0.0]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        s.app.dimensions.insert(21, (DType::PatternValue, step));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        s.add_r(AppPtr::from_addr(21), pattern).expect("the step");
        let main = s.main;
        s.initialise_g_node(main, pattern);
        s.prepare_patterned_for_resolve(d, true);
        s.prune_identity(main);
        (s, [g[1], g[2]], pattern)
    }

    #[test]
    fn a_rigid_step_of_zero_is_the_zero_r_node() {
        let (mut s, _, pattern) = linear(0.0);
        assert_eq!(s.zero_r_node(pattern), None, "the step is not rigid");
        let bond = s.g_nodes[pattern].radius_bonds.expect("the radius bonds");
        let first = crate::model::list::nodes_of(&s.radius_bonds, &s.radius_bond_lists, bond)[0];
        let r = s.radius_bonds[first].r_node;
        s.r_nodes[r].rigid = true;
        assert_eq!(s.zero_r_node(pattern), Some(r));
    }

    #[test]
    fn the_collapse_makes_the_zero_r_node_the_identical_and_prunes_the_star() {
        let (mut s, [a, b], pattern) = linear(0.5);
        let main = s.main;
        let stars: Vec<Id<DNode>> = s
            .active_bonds(pattern)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .filter(|&d| s.d_nodes[d].kind == PATTERN_STAR_D)
            .collect();
        assert_eq!(stars.len(), 1, "one star d node on the pattern");
        let mut outer = Vec::new();
        assert!(s.collapse_pattern(main, pattern, Some(&mut outer)));
        let zero = s.zero_r_node(pattern).expect("the new zero r node");
        assert_eq!(outer, [VNode::R(zero)]);
        assert_eq!(s.r_nodes[zero].kind, ConstraintKind::PATTERN_VALUE);
        let list = s.partitions[main].system_dimensions;
        let identical = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .find(|&d| {
                let [h1, h2] = s.d_nodes[d].bonds;
                [s.bonds[h1].g_node, s.bonds[h2].g_node] == [a, b]
            })
            .expect("the IDENTICAL of the two points");
        assert_eq!(
            s.d_nodes[identical].kind,
            ConstraintKind::COINCIDENT,
            "the make of an IDENTICAL of two points"
        );
        assert!(s.bonds[s.d_nodes[stars[0]].bonds[0]].passive, "the pruned star d node");
        assert!(s.g_nodes[pattern].pattern.as_ref().is_some_and(|x| x.byte_536));
        assert!(
            !s.collapse_pattern(main, pattern, None),
            "the second collapse finds the zero r node and no star"
        );
    }
}
