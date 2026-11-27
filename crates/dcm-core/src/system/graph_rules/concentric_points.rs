//! `DCM2_imply_identical_concentric_points(unknown_list, system_dimension_list)` (0xa3ed10, decompiled line 843 of
//! `prune_overconstrained`, 0x644410): an IDENTICAL for two points that are concentric with one circle and at one
//! position.
//!
//! # The measured path of `x2_comsol_circles`
//!
//! Measured with `gdb` (the global abort count of `DCM2_application_frustum::abort_dcm`, 0x547960): in the seventh
//! public `DCM_re_evaluate`, the rule acts in the call at the abort 4550. It makes one IDENTICAL (`make_constraint`
//! with the type 8 at 0xa3f284) and gives `true`. The rules start again, and the next pass prunes one d node with the
//! status 14 at the abort 4559 (the redundant CONCENTRIC of `partition_concentrics`). The calls at the aborts 4568 and
//! 4663 give `false`. The port does the same abort tests up to the call at 4550.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, GNode};
use crate::system::prepare::Box2;
use crate::system::{Partition, System};

/// The bit 0 of the flag word (+296) of a d node: an identity (IDENTICAL or COINCIDENT of two points).
const D_IDENTITY: u32 = 1;

/// The bit 1 of the property bits (+284) of a d node, which `collect_concentric_points` (0xa2b710) follows.
const CONCENTRIC_PROPERTY: i32 = 2;

/// The status 2 of a d node (`DCM2_s_node::status`) that `collect_concentric_points` does not follow.
const STATUS_2: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_imply_identical_concentric_points(unknown_list, system_dimension_list)` (0xa3ed10). The result is `true`
    /// if the rule makes an IDENTICAL. O(n · (b + c)) for n nodes, b bonds in the walks, and c concentric points.
    ///
    /// For each point g of the unknown list (+56) from the head, which no outer walk marks:
    ///
    /// 1. The walk of the component ([`Self::concentric_component_is_small`]) goes through the active identity bonds
    ///    and CONCENTRIC bonds from g. If the positions of the fixed nodes of the component do not fit in a box of the
    ///    linear resolution L, the rule goes to step 4.
    /// 2. The stack of `store_all_active(CONCENTRIC)` of g. F is g, or the fixed set of g (`fixed_set`) if g is not
    ///    fixed and has one. For each bond of the stack from the last push: the points of
    ///    [`Self::collect_concentric_points`] of the other node.
    /// 3. For each such point q from the last push: q goes on if its identity class (+144) is 0 or less or not the
    ///    class of F, and `allowed_implication(F, q)` is `true`. Then q becomes its fixed set if q is not fixed. If q
    ///    is not F, the rule makes an IDENTICAL of F and q.
    /// 4. `set_flag_on_identicals(g)` marks g and its identicals for the outer walk
    ///    ([`Self::mark_identicals`]).
    ///
    /// # Panics
    ///
    /// For the IDENTICAL of step 3 (0xa3f284): `collect_constraint_loops`, `DCM2_constraint_loop`, and
    /// `make_constraint` of two points come with task G.7, part w. Also for a fixed node of a component with no value.
    pub(crate) fn imply_identical_concentric_points(&mut self, p: Id<Partition>) -> bool {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut marked = HashSet::new();
        for g in nodes {
            if marked.contains(&g) || self.geometry(g).kind != GeometryKind::POINT {
                continue;
            }
            if self.concentric_component_is_small(g) {
                let mut bonds = Vec::new();
                self.store_active_bonds_of_kind(g, ConstraintKind::CONCENTRIC, None, &mut bonds);
                let f = self.fixed_set_node(g, None).unwrap_or(g);
                for &h in bonds.iter().rev() {
                    let mut points = Vec::new();
                    self.collect_concentric_points(self.other_node(h), &mut points, &mut HashSet::new(), None);
                    for &q in points.iter().rev() {
                        let class = self.g_nodes[q].identity_class;
                        if (class > 0 && self.g_nodes[f].identity_class == class) || !self.allowed_implication(f, q) {
                            continue;
                        }
                        let q = self.fixed_set_node(q, None).unwrap_or(q);
                        if q == f {
                            continue;
                        }
                        panic!(
                            "make_constraint of an IDENTICAL in DCM2_imply_identical_concentric_points (0xa3f284) comes \
                             with task G.7, part w"
                        );
                    }
                }
            }
            self.mark_identicals(g, None, &mut marked);
        }
        false
    }

    /// The walk of the component of the point `g` in `DCM2_imply_identical_concentric_points` (0xa3ed10, decompiled
    /// lines 96 to 217). The result is `false` if the rule abandons the component. O(n + b) for the n nodes and b
    /// active bonds of the component.
    ///
    /// A stack starts with g. For each node from the stack (the last push first): a fixed node (+140 is 0) adds its
    /// position (slot 169) to a box (`D3U_box2::add`). If the box is set and its width or its height is more than L
    /// (`comisd` with `ja`), the result is `false`. Then each active bond of the node with an identity d node (bit 0 of
    /// +296) or a CONCENTRIC (+236 is 2) pushes its other node, if the walk did not mark it. The walks read the count
    /// +16 of the bond list (+168), which is the count of the active bonds: the passive bonds are at the tail.
    ///
    /// # Panics
    ///
    /// For a fixed node with no value, or with a value that is not a point or a circle.
    fn concentric_component_is_small(&self, g: Id<GNode>) -> bool {
        let linear = self.globals.resolutions.linear;
        let mut area = Box2::UNSET;
        let mut seen = HashSet::from([g]);
        let mut stack = vec![g];
        while let Some(x) = stack.pop() {
            if self.g_nodes[x].fixed.0 == 0 {
                area.add(self.component_position(x));
                if area.set && (area.xmax - area.xmin > linear || area.ymax - area.ymin > linear) {
                    return false;
                }
            }
            for h in self.active_bonds(x) {
                let d = &self.d_nodes[self.bonds[h].d_node];
                if d.flags & D_IDENTITY == 0 && d.kind != ConstraintKind::CONCENTRIC {
                    continue;
                }
                let other = self.other_node(h);
                if seen.insert(other) {
                    stack.push(other);
                }
            }
        }
        true
    }

    /// The position (slot 169, `value(true)`) of a free node of a component: the point, or the centre of a circle.
    ///
    /// # Panics
    ///
    /// For a node with no value, or with a value that is not a point or a circle.
    fn component_position(&self, g: Id<GNode>) -> d3u::geom::Vec2 {
        match self.read_value(g) {
            Some(GeometryValue::Point { position }) => position,
            Some(GeometryValue::Circle { centre, .. }) => centre,
            other => panic!(
                "slot 169 of a node with the value {other:?} in DCM2_imply_identical_concentric_points (0xa3ed10) comes \
                 with task G.7"
            ),
        }
    }

    /// `collect_concentric_points(g, stack, flag, from)` (0xa2b710, static): push the points that are concentric with
    /// `g`. O(n + b) for the nodes and the active bonds of the walk.
    ///
    /// If the walk did not mark g, it marks g. For each active bond of g from the head: a d node that is `from`, that
    /// has no bit 1 in its property bits (+284), or that has the status 2 (`DCM2_s_node::status`) does not count.
    /// Else a point at the other end goes on the stack, and another node continues the walk with its d node as
    /// `from`. At the end the walk removes the mark of g (`reset_flag`), thus the marks guard only the path.
    pub(crate) fn collect_concentric_points(
        &self,
        g: Id<GNode>,
        out: &mut Vec<Id<GNode>>,
        path: &mut HashSet<Id<GNode>>,
        from: Option<Id<crate::system::nodes::DNode>>,
    ) {
        if !path.insert(g) {
            return;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from || self.d_nodes[d].properties & CONCENTRIC_PROPERTY == 0 || self.d_status(d) == STATUS_2
            {
                continue;
            }
            let other = self.other_node(h);
            if self.geometry(other).kind == GeometryKind::POINT {
                out.push(other);
            } else {
                self.collect_concentric_points(other, out, path, Some(d));
            }
        }
        path.remove(&g);
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, from, false)` (0x5efc50 and 0x5e1730): mark g, then each node
    /// that the walk did not mark through the active identity bonds (bit 0 of d +296) other than `from`. O(n + b) in the
    /// identicals.
    fn mark_identicals(&self, g: Id<GNode>, from: Option<Id<Bond>>, marked: &mut HashSet<Id<GNode>>) {
        marked.insert(g);
        for h in self.active_bonds(g) {
            if Some(h) == from || self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if !marked.contains(&other) {
                self.mark_identicals(other, Some(pair), marked);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A circle (application pointer 1) and two points (2 and 3) with a CONCENTRIC (10 and 11) to the circle. The
    /// first point is at the centre (0, 0), and the second point at `second`. Return the system and the three nodes.
    fn two_concentric_points(second: [f64; 2], fixed: bool) -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point(second));
        app.dimensions.insert(10, (DType::Concentric, 0.0));
        app.dimensions.insert(11, (DType::Concentric, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        if fixed {
            s.fix(g[1]);
            s.fix(g[2]);
        }
        let ds = [(10, g[1]), (11, g[2])]
            .map(|(a, point)| s.add_d(AppPtr::from_addr(a), g[0], point).expect("a CONCENTRIC"));
        let main = s.main;
        s.initialise_nodes(main, false);
        for d in ds {
            s.d_nodes[d].properties |= super::CONCENTRIC_PROPERTY;
        }
        (s, [g[0], g[1], g[2]])
    }

    #[test]
    fn the_points_of_a_circle_are_its_concentric_points() {
        let (s, [circle, a, b]) = two_concentric_points([0.0, 0.0], false);
        let mut points = Vec::new();
        s.collect_concentric_points(circle, &mut points, &mut HashSet::new(), None);
        assert_eq!(points.iter().copied().collect::<HashSet<_>>(), HashSet::from([a, b]));
        // From a point, the walk goes through the circle with its d node as `from`, thus to the second point only. It
        // removes its marks at the end.
        let mut points = Vec::new();
        let mut path = HashSet::new();
        s.collect_concentric_points(a, &mut points, &mut path, None);
        assert!(path.is_empty());
        assert_eq!(points, [b]);
        // A d node without the bit 1 of +284 does not count.
        let mut s = s;
        for d in s.d_nodes.iter().map(|(d, _)| d).collect::<Vec<_>>() {
            s.d_nodes[d].properties = 0;
        }
        let mut points = Vec::new();
        s.collect_concentric_points(circle, &mut points, &mut HashSet::new(), None);
        assert!(points.is_empty());
    }

    #[test]
    fn two_fixed_points_at_two_positions_are_not_a_small_component() {
        let (s, [_, a, b]) = two_concentric_points([5.0, 0.0], true);
        assert!(!s.concentric_component_is_small(a));
        assert!(!s.concentric_component_is_small(b));
        let (s, [_, a, _]) = two_concentric_points([5.0, 0.0], false);
        assert!(
            s.concentric_component_is_small(a),
            "the free nodes do not go into the box"
        );
        // No identity bond: the marks of the outer walk are the node only.
        let mut marked = HashSet::new();
        s.mark_identicals(a, None, &mut marked);
        assert_eq!(marked, HashSet::from([a]));
    }

    #[test]
    fn two_fixed_points_give_no_identical() {
        let (mut s, _) = two_concentric_points([5.0, 0.0], true);
        let main = s.main;
        assert!(!s.imply_identical_concentric_points(main));
        // At one position, `allowed_implication` of two fixed points is `false`.
        let (mut s, _) = two_concentric_points([0.0, 0.0], true);
        assert!(!s.imply_identical_concentric_points(main));
    }

    #[test]
    #[should_panic(expected = "make_constraint of an IDENTICAL in DCM2_imply_identical_concentric_points (0xa3f284)")]
    fn two_free_points_with_one_circle_stop_at_the_identical() {
        let (mut s, _) = two_concentric_points([0.0, 0.0], false);
        let main = s.main;
        let _ = s.imply_identical_concentric_points(main);
    }
}
