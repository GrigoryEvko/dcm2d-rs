//! The split of a circle in the node resolve (task G.7): `split_position` (0x9029b0) and the split child
//! `DCM2_position_g_node` (0x220 bytes, constructor 0x35f390, vtable 0xdaee48).
//!
//! The resolve of a circle with the resolvable code 1 (0x90f230, the types 2 and 12) splits the circle. The child
//! takes the `EQUAL_RADIUS` (type 12) and type 75 bonds and all the radius bonds of the circle, and a new
//! `EQUAL_RADIUS` joins the circle and the child. Thus the circle resolves its centre first, and the child resolves
//! the radius later.
//!
//! The overrides of the class (each slot of the vtable at 0xdaee48 that is not the slot of the base vtable of
//! `DCM2_g_node`, read in the relocations):
//!
//! | Slot | Function | Port |
//! |---|---|---|
//! | 0, 1 | the destructors (0x35cbe0, 0x35cbf0) | the erase of the child (`erase_split_child`) |
//! | 55 | `system` (0x35c7b0, also of the radius and the angular child): 1 | [`System::system_node`] |
//! | 57 | `non_application_node` (0x35c7c0): 1 | the copy geometry is internal |
//! | 59 | `position_only_partner` (0x35c840): the parent | [`System::position_only_partner`] |
//! | 61 | `resolve_partner(c)` (0x35c850): the parent for the component 2 | [`System::resolve_partner`] |
//! | 62, 63 | `original` (0x35c820): slot 62 of the parent | [`System::split_original`] |
//! | 68 | `set_output_status` (0x35c830): slot 68 of the parent | [`System::set_output_status`] |
//! | 114 | `radius_only` (0x35c7c0): 1 | [`System::radius_only`] |
//! | 357, 358, 361, 362, 363 | the export functions | no export of the internal nodes in the port |
//!
//! The base slots that read the node data (+112) give the result of a node with no split child data: slot 48
//! (`parent`) gives null, slot 60 (`radius_only_partner`) gives null, slot 113 (`angle_only`) and slot 115
//! (`centre_only`) give `false`.
//!
//! The removal of the child is the removal of a radius child (refer to `erase_split_child` in `resolve/split.rs`).
//! Before it, `DCM2_r_node::clean_up` (0x943a10) of each r node of the partition moves its radius bond back to the
//! geometry node of the r node (+240), because `DCM2_hr_node::move_to_g_node` (0x61e370) does not change +240.

use dcm_frustum::app::Application;

use super::S_INDEX_SET;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, move_to_list, move_to_tail};
use crate::system::nodes::{DNode, GNode, Geometry, RadiusBond};
use crate::system::type_classes::internal_freedom::{EqualIntfNode, RADIUS, intf_index};
use crate::system::{Partition, System};

/// The constraint type 75 that `split_position` moves to the child with the `EQUAL_RADIUS` bonds
const TYPE_75: i32 = 75;

/// The component 2 (the radius) of `DCM2_g_component`, for which slot 61 of a position child gives the parent
pub const RADIUS_COMPONENT: i32 = 2;

/// The data of a `DCM2_position_g_node` at +536. The parent (+528) is [`GNode::original`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PositionData {
    /// The `EQUAL_RADIUS` between the parent and the child (+536). The constructor writes null, and
    /// `split_position` writes the d node only with its third argument.
    pub equal_radius: Option<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// The constructor of `DCM2_position_g_node(parent, U)` (0x35f390, 0x220 bytes): a split child of the circle
    /// `parent` at the head of the list `unknown`. Return the child. O(m) in the members of the internal freedom.
    ///
    /// 1. The g node constructor (0x5e4ee0) with the arguments of the radius child: a `DCM2_copy_geometry` around the
    ///    geometry of the parent, with the next creation number of the manager +36.
    /// 2. +528 = `parent`, +536 = null, then `DCM2_g_node::initialise` (0x5fa9b0).
    /// 3. The equal radius class (+156) of the parent. The identity class (+144) and the concentric class (+152) get
    ///    the counters +2508 and +2512 of the partition after their increment.
    /// 4. If the parent has an internal freedom of the type RADIUS (`internal_freedom(3)`, 0x6608c0, in the active
    ///    tt): a `DCM2_equal_intf_node(child, 3, f)` (0x661210). It goes to the head of the members of f, and
    ///    `DCM2_internal_freedom::add(child, 3)` follows. The child has no g type class data (+440), thus the record
    ///    of the child does not get the node.
    /// 5. The depth (+272) of the parent. With the manager globals byte +19 the heap key (+264), else
    ///    `set_s_index(parent +256)` (0x901f30): a copy of the s index data, and the mask 0x20000000 of +488.
    ///
    /// No state in the port: `set_graph_depth` (the port does not keep +448) and `store_in_cache` (no positions cache).
    /// An error of `add` marks the types tables of the active tt.
    fn new_position_g_node(&mut self, p: Id<Partition>, parent: Id<GNode>, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let id = self.g_nodes[parent].geometry;
        let copy = Geometry::copy_of(&self.geometries[id], id);
        let bonds = self.bond_lists.insert(NodeList::new());
        let child = self.insert_g_node(copy, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, child, Some(unknown), None);
        self.set_creation_number(child);
        self.g_nodes[child].original = Some(parent);
        self.g_nodes[child].position = Some(PositionData::default());
        self.initialise_g_node(p, child);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, concentric) = (plan.identity_count, plan.class_counts.0);
        let radius = self.g_nodes[parent].classes[2];
        let node = &mut self.g_nodes[child];
        node.classes[2] = radius;
        node.identity_class = identity;
        node.classes[1] = concentric;
        let tt = self.active_tt(p);
        if let Some(f) = self.internal_freedom_of(parent, RADIUS, tt) {
            self.type_classes.freedoms[f].members.insert(
                0,
                EqualIntfNode {
                    g: child,
                    index: intf_index(RADIUS),
                    dim: RADIUS,
                },
            );
            if let Err(reason) = self.add_to_internal_freedom(f, child, RADIUS) {
                self.mark_type_classes_unported(p, tt, reason);
            }
        }
        let best_code = self.globals.use_best_code;
        let (depth, heap_key, s_index, case) = {
            let node = &self.g_nodes[parent];
            (node.depth, node.heap_key, node.s_index, node.s_index_case)
        };
        let node = &mut self.g_nodes[child];
        node.depth = depth;
        if best_code {
            node.heap_key = heap_key;
        } else {
            node.s_index = s_index;
            node.s_index_case = case;
            node.flags |= S_INDEX_SET;
        }
        child
    }

    /// `DCM2_g_node::split_position(U, D, make)` (0x9029b0): make a split child of the circle `g` in `unknown`, move
    /// the `EQUAL_RADIUS` (12) and type 75 bonds and all the radius bonds to it, and, with `make`, join the two with an
    /// `EQUAL_RADIUS` in the list `list`. Return the child. O(b + r) in the bonds and the radius bonds of `g`.
    ///
    /// 1. The child (the constructor 0x35f390, `new_position_g_node`).
    /// 2. The loop reads the active count n of the bond list (+168) one time, at its start. It walks the first n bonds
    ///    from the head, and reads the next bond before the move. A bond of the type 12 or 75 goes to the child
    ///    ([`Self::move_bond_to_g_node`]).
    /// 3. If the list of the radius bonds (+176) is not null: the same walk over its first n radius bonds, with n its
    ///    active count. Each one goes to the child ([`Self::move_radius_bond_to_g_node`]).
    /// 4. With `make`: `make_constraint(g, child, EQUAL_RADIUS, D, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` (0x5f0ff0)
    ///    goes to +536.
    pub fn split_position(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
        list: Id<NodeList<DNode>>,
        make: bool,
    ) -> Id<GNode> {
        let child = self.new_position_g_node(p, g, unknown);
        let n = self.g_nodes[g].bond_counts.0[0];
        let mut next = self.bond_lists[self.g_nodes[g].bonds].head();
        for _ in 0..n.max(0) {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if kind == ConstraintKind::EQUAL_RADIUS || kind.0 == TYPE_75 {
                self.move_bond_to_g_node(h, child);
            }
        }
        if let Some(radius_list) = self.g_nodes[g].radius_bonds {
            let n = self.g_nodes[g].radius_bond_counts.0[0];
            let mut next = self.radius_bond_lists[radius_list].head();
            for _ in 0..n.max(0) {
                let Some(h) = next else { break };
                next = self.radius_bonds[h].links.next();
                self.move_radius_bond_to_g_node(h, child);
            }
        }
        if make {
            let d = self.make_constraint(g, child, ConstraintKind::EQUAL_RADIUS, list);
            let data = self.g_nodes[child]
                .position
                .as_mut()
                .expect("the child of split_position is a position node");
            data.equal_radius = Some(d);
        }
        child
    }

    /// `DCM2_hr_node::move_to_g_node(g)` (0x61e370): move a radius bond to the list of the radius bonds (+176) of `g`.
    /// The r node (+240) does not change. O(1).
    ///
    /// `verify_hr_list` (0x5e4450) makes the list of `g` if it is null. The count of all radius bonds (+20) of the old
    /// list decreases by 1. A passive bond goes to the head of the new list and then to its tail. An active bond also
    /// decreases the active count (+16) of the old list, goes to the head of the new list, and increases the active
    /// count of the new list. Then the count of all radius bonds of the new list increases by 1.
    pub fn move_radius_bond_to_g_node(&mut self, h: Id<RadiusBond>, g: Id<GNode>) {
        let target = match self.g_nodes[g].radius_bonds {
            Some(list) => list,
            None => {
                let list = self.radius_bond_lists.insert(NodeList::new());
                self.g_nodes[g].radius_bonds = Some(list);
                list
            }
        };
        let old = self.radius_bonds[h].g_node;
        let passive = self.radius_bonds[h].passive;
        self.g_nodes[old].radius_bond_counts.0[1] -= 1;
        if !passive {
            self.g_nodes[old].radius_bond_counts.0[0] -= 1;
        }
        move_to_list(
            &mut self.radius_bonds,
            &mut self.radius_bond_lists,
            h,
            Some(target),
            None,
        );
        self.radius_bonds[h].g_node = g;
        if passive {
            move_to_tail(&mut self.radius_bonds, &mut self.radius_bond_lists, h);
        } else {
            self.g_nodes[g].radius_bond_counts.0[0] += 1;
        }
        self.g_nodes[g].radius_bond_counts.0[1] += 1;
    }

    /// The radius bond part of `DCM2_r_node::clean_up()` (slot 37, 0x943a10): if the radius bond (+120) of `r` is not
    /// on the list of the geometry node of `r` (+240), [`Self::move_radius_bond_to_g_node`] moves it there. Only
    /// `split_position` moves a radius bond. O(1).
    pub(crate) fn clean_up_radius_bond(&mut self, r: Id<crate::system::nodes::RNode>) {
        let (g, h) = (self.r_nodes[r].g_node, self.r_nodes[r].bond);
        if self.radius_bonds[h].g_node != g {
            self.move_radius_bond_to_g_node(h, g);
        }
    }

    /// `DCM2_g_node::radius_only()` (slot 114): `true` for a position child (0x35c7c0 gives 1). The base function
    /// (0x35c810) gives `false`. O(1).
    #[must_use]
    pub fn radius_only(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].position.is_some()
    }

    /// `DCM2_g_node::resolve_partner(c)` (slot 61) for the component `component`: the parent of a split child for the
    /// component of its class, else `None`. The base function (0x5e53f0) gives null. A position child (0x35c850)
    /// gives the parent for the component 2 (the radius), a radius child (0x35c880) for the component 512, and an
    /// angular child (0x35c7f0) for the component 1. O(1).
    #[must_use]
    pub fn resolve_partner(&self, g: Id<GNode>, component: i32) -> Option<Id<GNode>> {
        let node = &self.g_nodes[g];
        let parent = node.original?;
        let own = if node.position.is_some() {
            RADIUS_COMPONENT
        } else if node.angular.is_some() {
            1
        } else {
            512
        };
        (component == own).then_some(parent)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// The point 1, the circle 2, a CONCENTRIC (3) between them, a radius (5) on the circle, and an EQUAL_RADIUS (7)
    /// between the circle 2 and the circle 6.
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([1.9, 2.6])),
            (2, Shape::Circle([1.9, 2.6], 0.85)),
            (6, Shape::Circle([4.0, 0.0], 1.0)),
        ]);
        app.dimensions.insert(3, (DType::Concentric, 0.0));
        app.dimensions.insert(5, (DType::Radius, 0.83));
        app.dimensions.insert(7, (DType::EqualRadius, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = [1, 2, 6]
            .into_iter()
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(3), g[0], g[1]).expect("a concentric");
        s.add_r(AppPtr::from_addr(5), g[1]).expect("a radius");
        s.add_d(AppPtr::from_addr(7), g[1], g[2]).expect("an equal radius");
        s
    }

    #[test]
    fn split_position_moves_the_equal_radius_and_the_radius_bonds() {
        let mut s = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let circle = s
            .g_nodes
            .iter()
            .map(|(g, _)| g)
            .find(|&g| s.geometry(g).app == AppPtr::from_addr(2))
            .expect("the circle 2");
        let list = s.partitions[main].system_dimensions;
        let child = s.split_position(main, circle, unknown, list, true);
        assert_eq!(s.g_lists[unknown].head(), Some(child));
        assert_eq!(s.g_nodes[child].original, Some(circle));
        assert!(s.radius_only(child) && !s.radius_only(circle));
        assert_eq!(s.position_only_partner(child), Some(circle));
        assert_eq!(s.split_original(child), circle);
        assert_eq!(s.resolve_partner(child, 2), Some(circle));
        assert_eq!(s.resolve_partner(child, 512), None);
        let app = |s: &System<TestApp>, g| -> Vec<usize> {
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
                .into_iter()
                .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
                .collect()
        };
        // The child holds the new EQUAL_RADIUS and the EQUAL_RADIUS 7. The circle keeps the CONCENTRIC 3.
        assert_eq!(app(&s, child), [0, 7]);
        assert_eq!(app(&s, circle), [0, 3]);
        let d = s.g_nodes[child]
            .position
            .and_then(|data| data.equal_radius)
            .expect("the EQUAL_RADIUS +536");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::EQUAL_RADIUS);
        // The radius bond of the r node 5 is on the child, and the r node keeps the circle.
        let r = s.r_nodes.iter().map(|(r, _)| r).next().expect("the r node 5");
        let h = s.r_nodes[r].bond;
        assert_eq!((s.radius_bonds[h].g_node, s.r_nodes[r].g_node), (child, circle));
        assert_eq!(s.g_nodes[child].radius_bond_counts.0, [1, 1]);
        assert_eq!(s.g_nodes[circle].radius_bond_counts.0, [0, 0]);
        // The clean-up of the r node moves the radius bond back.
        s.clean_up_radius_bond(r);
        assert_eq!(s.radius_bonds[h].g_node, circle);
        assert_eq!(s.g_nodes[circle].radius_bond_counts.0, [1, 1]);
        assert_eq!(s.g_nodes[child].radius_bond_counts.0, [0, 0]);
    }

    #[test]
    fn the_reset_removes_the_position_child() {
        let mut s = system();
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let circle = s
            .g_nodes
            .iter()
            .map(|(g, _)| g)
            .find(|&g| s.geometry(g).app == AppPtr::from_addr(2))
            .expect("the circle 2");
        let list = s.partitions[main].system_dimensions;
        let child = s.split_position(main, circle, unknown, list, true);
        let geometries = s.geometries.len();
        s.partitions[main].e_status = 1;
        s.reset(main, false);
        assert!(!s.g_nodes.contains(child));
        assert_eq!(s.geometries.len(), geometries - 1);
        let r = s.r_nodes.iter().map(|(r, _)| r).next().expect("the r node 5");
        assert_eq!(s.radius_bonds[s.r_nodes[r].bond].g_node, circle);
        assert_eq!(s.g_nodes[circle].radius_bond_counts.0, [1, 1]);
        let bonds: Vec<usize> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[circle].bonds)
            .into_iter()
            .map(|h| s.d_nodes[s.bonds[h].d_node].app.addr())
            .collect();
        assert_eq!(bonds.len(), 2);
    }
}
