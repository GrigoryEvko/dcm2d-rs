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
//!
//! The rule acts one time in each of the seven `re_evaluate` calls from the seventh, at the aborts 4550, 5385, 6158,
//! 6938, 7707, 8576, and 9369 (measured, 10078 aborts in the session). In each act:
//!
//! - F is the free point 19 and q the free point 1 (the creation numbers of the geometries, +36), with the fixed
//!   state 2. The identity classes (+144) are 20 and 21, 19 and 20, or 21 and 22, and the two concentric classes
//!   (+152) are the same (17 or 19). The two points are in the unknown list of the rule.
//! - `collect_constraint_loops(0)` is `true` at 0xa3f205, and `add_path` (0x318e10) adds the three CONCENTRIC d nodes
//!   31, 117, and 1 (the creation numbers, from F to q). `add_implied` (0x317e60) adds the new d node.
//! - The D list of the make is the second argument of the rule (the system dimension list).
//! - The new d node has the type 6, the rows 2, the flag word 0x101, the property bits 7, and the vtable 0xdb7590
//!   (slot 253 is 0x408890 and slot 58 is 0x4145f0). Its creation numbers are 133, 160, 190, 222, 254, 286, and 318.
//!   After the make, F has the identity class of q.
//! - In the next pass of the rules, `partition_concentrics` (0x48de50) from F goes through the new IDENTICAL to q,
//!   then through the CONCENTRIC d nodes 1 and 117 to the circle 20. There the CONCENTRIC 31 of the circle and F is
//!   redundant: `DCM2_d_node::prune(14)` (0x4145f0, with no helper object at +288) gives `true`.
//! - In `process_statuses` at the abort 5202, the pruned CONCENTRIC 31 has the equivalence chain 117, 1, and 133
//!   (`correct_pruned_status`, 0x4155b0), through the property bit 1 of the new IDENTICAL.
//!
//! The markers of the port and of the original agree from the abort 1 to the abort 5380 (measured with `gdb` on the
//! original and with temporary prints in the port): the calls of the rule, each `prune_without_t_nodes` (0x4144f0)
//! with its d node and its status, the estimates of the local `mark_resolved` (0x683c90, for example
//! 0x3fcf400065cf9e06 at the abort 5002), `end_of_resolve`, `process_statuses`, and each `correct_pruned_status` of a
//! pruned d node. The calls 3 and 4 of `DCM2_t_c_pl` (0x2e1fd0, at the aborts 5057 and 5134) get the inputs and give
//! the transforms of the measured calls of the unit test of `construct::non_rigid`, in bits.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::prepare::Box2;
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// A `DCM2_constraint_loop` (0x70 bytes, constructor 0x316480) with the name "imply_identical_concentric_points" of
/// `DCM2_imply_identical_concentric_points` (0xa3ed10). The constructor puts the loop into the loop list of the
/// partition (+256), and `clean_up_nodes` (0x640850) empties the list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConcentricPointLoop {
    /// The members of `add_path(F, q, POSITION)` (0x318e10): the d nodes of the path from F to q
    /// (`System::position_path`), each one time
    pub members: Vec<Id<DNode>>,
    /// The new IDENTICAL of `add_implied` (0x317e60)
    pub implied: Id<DNode>,
}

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
    ///    is not F, the rule makes an IDENTICAL of F and q ([`Self::imply_identical`]), and the walk of the stack
    ///    continues.
    /// 4. `set_flag_on_identicals(g)` marks g and its identicals for the outer walk
    ///    ([`Self::mark_identicals`]).
    ///
    /// # Panics
    ///
    /// As [`Self::imply_identical`], and for a fixed node of a component with no value.
    pub(crate) fn imply_identical_concentric_points(&mut self, p: Id<Partition>) -> bool {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut marked = HashSet::new();
        let mut acted = false;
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
                        if q != f {
                            self.imply_identical(p, f, q);
                            acted = true;
                        }
                    }
                }
            }
            self.mark_identicals(g, None, &mut marked);
        }
        acted
    }

    /// The act of `DCM2_imply_identical_concentric_points` (0xa3ed10, 0xa3f1ef to 0xa3f2a0) for the points F and q of
    /// the partition `p`. O(n + b) for the nodes and the active bonds of the path, plus the make.
    ///
    /// 1. `collect_constraint_loops(0)` (0x316130) of the partition of F. With `true`, a `DCM2_constraint_loop`
    ///    ("imply_identical_concentric_points") gets the members of `add_path(F, q, POSITION)` (0x318e10,
    ///    [`Self::position_path`]).
    /// 2. `make_constraint(F, IDENTICAL, q, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0,
    ///    [`Self::make_identical`]) with the system dimension list D of `p` (the second argument of the rule).
    /// 3. With the loop: `add_implied` (0x317e60) of the new d node and `loop_complete` (0x316910). The loop goes into
    ///    [`crate::system::plan::PlanState::concentric_point_loops`].
    ///
    /// # Panics
    ///
    /// As [`Self::make_identical`].
    fn imply_identical(&mut self, p: Id<Partition>, f: Id<GNode>, q: Id<GNode>) {
        let looped = self.collect_constraint_loops(self.partition_of(f), 0);
        let members = looped.then(|| self.position_path(f, q));
        let list = self.partitions[p].system_dimensions;
        let implied = self.make_identical(p, f, q, list);
        if let Some(members) = members {
            let record = ConcentricPointLoop { members, implied };
            self.partitions[p].plan.concentric_point_loops.push(record);
        }
    }

    /// The d nodes that `DCM2_constraint_loop::add_path(from, to, POSITION)` (0x318e10) adds to a loop: the stack of
    /// `stack_equivalence_path(to, POSITION, stack, true, false, false)` (0x27f510, with its part 0x27bc70) of `from`,
    /// from the top. The result is empty if there is no path. O(n + b) for the nodes and the active bonds of the walk.
    ///
    /// The walk is a depth-first search with one flag set for the full walk, which first holds `from`. For each active
    /// bond of a node from the head (the count +16, thus `a5` false), the d node goes on if the component of its first
    /// bond (`DCM2_h_node::applies_to` of +120) includes 512, and if it is an identity (bit 0 of +296) or a CONCENTRIC
    /// (+236 is 2). Then the other node goes on if it has no flag: if it is `to`, or if the walk from it finds `to`, the
    /// d node goes on the stack (after the deeper ones), and the walk stops. The members are the d nodes of the path
    /// from `from` to `to`.
    ///
    /// `add_path` replaces a d node with the star node +544 of its slot 324 (`star_d_node`, 0x9cad10) if that slot
    /// gives a node. Measured in `x2_comsol_circles`: the members are the three CONCENTRIC d nodes of the path, thus the
    /// slot gives null for them. `DCM2_flagged_nodes_base::push` keeps each member one time, and a path has each d node
    /// one time.
    pub(crate) fn position_path(&self, from: Id<GNode>, to: Id<GNode>) -> Vec<Id<DNode>> {
        let mut flagged = HashSet::from([from]);
        let mut stack = Vec::new();
        if from != to {
            self.position_path_from(from, to, &mut flagged, &mut stack);
        }
        stack.reverse();
        stack
    }

    /// The walk of `stack_equivalence_path` (0x27bc70, the component 512) from `g`: `true` if it finds `to`. The d
    /// nodes of the path go on `stack`, the last d node first. O(n + b) for the nodes and the active bonds of the walk.
    fn position_path_from(
        &self,
        g: Id<GNode>,
        to: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<DNode>>,
    ) -> bool {
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            let position = self.applies_to(node.bonds[0]).0 & GComp::POSITION.0 == GComp::POSITION.0;
            let equivalence = node.flags & D_IDENTITY != 0 || node.kind == ConstraintKind::CONCENTRIC;
            if !position || !equivalence {
                continue;
            }
            let other = self.other_node(h);
            if !flagged.insert(other) {
                continue;
            }
            if other == to || self.position_path_from(other, to, flagged, stack) {
                stack.push(d);
                return true;
            }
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
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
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

    /// The CONCENTRIC d node of the circle `circle` and the point `point` of [`two_concentric_points`]. O(d).
    fn concentric_of(s: &System<TestApp>, circle: Id<GNode>, point: Id<GNode>) -> Id<DNode> {
        s.d_nodes
            .iter()
            .find(|(_, n)| n.bonds.map(|h| s.bonds[h].g_node) == [circle, point])
            .map(|(d, _)| d)
            .expect("a CONCENTRIC of the circle and the point")
    }

    #[test]
    fn the_path_between_two_concentric_points_goes_through_the_circle() {
        let (mut s, [circle, a, b]) = two_concentric_points([0.0, 0.0], false);
        let (da, db) = (concentric_of(&s, circle, a), concentric_of(&s, circle, b));
        assert_eq!(s.position_path(a, b), [da, db]);
        assert_eq!(s.position_path(b, circle), [db]);
        assert!(s.position_path(a, a).is_empty());
        // A d node that is not a CONCENTRIC and not an identity does not count: with two DISTANCE d nodes, there is no
        // path.
        for d in [da, db] {
            s.d_nodes[d].kind = ConstraintKind::DISTANCE;
        }
        assert!(s.position_path(a, b).is_empty());
    }

    #[test]
    fn two_free_points_with_one_circle_get_an_identical_and_a_loop() {
        let (mut s, [circle, a, b]) = two_concentric_points([0.0, 0.0], false);
        // The identity classes of the measured act: 20 and 21.
        s.g_nodes[a].identity_class = 20;
        s.g_nodes[b].identity_class = 21;
        let main = s.main;
        let counter = s.globals.node_counter;
        let before: HashSet<Id<DNode>> = s.d_nodes.iter().map(|(d, _)| d).collect();
        assert!(s.imply_identical_concentric_points(main));
        let new: Vec<Id<DNode>> = s
            .d_nodes
            .iter()
            .map(|(d, _)| d)
            .filter(|d| !before.contains(d))
            .collect();
        let [d] = new[..] else {
            panic!("one new d node, not {new:?}")
        };
        let node = &s.d_nodes[d];
        let ends = node.bonds.map(|h| s.bonds[h].g_node);
        // The measured d node: the type 6, the rows 2, the flag word 0x101, and the property bits 7, with the next
        // creation number. F is the first end, and it gets the identity class of q.
        assert_eq!(
            (node.kind, node.rows, node.flags, node.properties, node.creation_number),
            (ConstraintKind::COINCIDENT, 2, 0x101, 7, counter + 1)
        );
        let [f, q] = ends;
        assert!(ends == [a, b] || ends == [b, a]);
        assert_eq!(s.g_nodes[f].identity_class, s.g_nodes[q].identity_class);
        let system = s.partitions[main].system_dimensions;
        assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, system), [d]);
        // The loop: the path from F to q through the circle, then the new d node.
        let members = vec![concentric_of(&s, circle, f), concentric_of(&s, circle, q)];
        assert_eq!(
            s.partitions[main].plan.concentric_point_loops,
            [super::ConcentricPointLoop { members, implied: d }]
        );
        // The next call finds the two points in one class: no new d node.
        assert!(!s.imply_identical_concentric_points(main));
        assert_eq!(s.d_nodes.iter().count(), before.len() + 1);
    }

    #[test]
    fn two_points_with_two_concentric_classes_get_the_class_of_the_second_end() {
        let (mut s, [circle, a, b]) = two_concentric_points([0.0, 0.0], false);
        s.g_nodes[a].classes[1] = 3;
        s.g_nodes[b].classes[1] = 4;
        s.g_nodes[circle].classes[1] = 3;
        let main = s.main;
        let before: HashSet<Id<DNode>> = s.d_nodes.iter().map(|(d, _)| d).collect();
        assert!(s.imply_identical_concentric_points(main));
        let (_, node) = s
            .d_nodes
            .iter()
            .find(|(d, _)| !before.contains(d))
            .expect("one new d node");
        let [f, q] = node.bonds.map(|h| s.bonds[h].g_node);
        let class = s.g_nodes[q].classes[1];
        // The walk gives the class of q to each node of the ring of F with the old class of F.
        let changed = [a, b, circle].map(|g| s.g_nodes[g].classes[1]);
        assert_eq!(s.g_nodes[f].classes[1], class);
        assert!(changed.iter().all(|&c| c == class), "{changed:?}");
    }
}
