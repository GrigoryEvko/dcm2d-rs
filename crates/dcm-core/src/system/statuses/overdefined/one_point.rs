//! `DCM2_find_one_point_components` (0x76be10) and its recursion `find_one_point_splits` (0x76b550): the components
//! of the graph of the bonds of one bond type that a cut vertex (one point) divides (task K.2, part b).
//!
//! The walk is a depth-first search on the families of g nodes. Each level gets a `DCM2_node_list` (0x50 bytes,
//! vtable 0xdfa0f8) of components in the list of lists (`DCM2_component_list_list`, vtable 0xda7d90). Each tree edge
//! gets a `DCM2_component` (0x880 bytes, vtable 0xdfa008) at the head of the list of its level. The int +48 of each g
//! node (`DCM2_global_data::reserve_ints`) holds the level of the node, and the walk writes 0 again at its end.
//!
//! Measured with `gdb` in step 62 of `c8_over_defined_rectangle`: four families (lines 5, 7, 6, and 8), no bond to a
//! node that the walk found before, and no call of `DCM2_component::include` (0x76b2d0). Thus each component has one
//! d node and its low level is its depth. A loop of bonds gives a back edge: the component of the loop gets a low level
//! under its depth, and it goes into the component of the level before it.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// A `DCM2_component` (0x880 bytes, vtable 0xdfa008) of `find_one_point_splits` (0x76b550).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Component {
    /// The level of the g node at the start of the tree edge (+52)
    pub depth: i32,
    /// The lowest level at the other end of a bond of the component (+56). The constructor writes the depth.
    pub low: i32,
    /// The stack of the d nodes (+64 thru +1087, the top at +1096, the count at +1104). The last entry is the top,
    /// thus the index 0 of the original is the last entry. The constructor pushes the d node of the tree edge.
    pub d_nodes: Vec<Id<DNode>>,
    /// The stack of the g nodes (+1120 thru +2143, the top at +2152, the count at +2160). The last entry is the top.
    pub g_nodes: Vec<Id<GNode>>,
}

/// The list of the components of one level (`DCM2_node_list`, 0x50 bytes, vtable 0xdfa0f8). Its node (+16) is in the
/// list of lists.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ComponentList {
    /// The g node of the level (+72)
    pub g: Id<GNode>,
    /// The components, the head first. The `DCM2_node` constructor (0x730330) puts a new node at the head.
    pub components: Vec<Component>,
}

/// A `DCM2_d_node_condition` of `DCM2_find_one_point_components` (0x76be10): `None` is the null condition.
pub(crate) type DNodeCondition<'a, S> = Option<&'a dyn Fn(&S, Id<DNode>) -> bool>;

/// The state of one walk of `DCM2_find_one_point_components` (0x76be10).
struct OnePointWalk {
    /// The bond type: a bit of the property bits (+284) of a d node
    bond_type: u32,
    /// The stack `stack<DCM2_g_node *, 128>` of the walk: each g node that got a level
    leveled: Vec<Id<GNode>>,
    /// The components. A list holds the indices.
    components: Vec<Component>,
    /// The lists in the order of the list of lists: each level puts its list at the tail (`move_to_tail`). `None` is
    /// a list that `DCM2_node::erase` (slot 21, 0x72ff80) removed.
    lists: Vec<Option<(Id<GNode>, Vec<usize>)>>,
}

impl<F: Application> System<F> {
    /// `DCM2_find_one_point_components(g, bond_type, lists, null)` (0x76be10): the lists of the components of the
    /// graph of the bonds of `bond_type` from `g`, in the order of the list of lists. O(n + b) in the g nodes and the
    /// bonds of the connected part of the graph.
    ///
    /// 1. `find_one_point_splits(g, bond_type, lists, stack, h_stack, g_stack, 1, null, null, null)` (0x76b550): refer
    ///    to `find_one_point_splits` in the source code.
    /// 2. Each g node of the stack gets 0 in its int +48 ([`GNode::number`]).
    ///
    /// The other caller, `DCM2_pp_alignment_handler::flag_OD_loops` (0x85cea0), gives a d node condition: refer to
    /// `find_one_point_components_with`.
    pub fn find_one_point_components(&mut self, g: Id<GNode>, bond_type: u32) -> Vec<ComponentList> {
        self.find_one_point_components_with(g, bond_type, None)
    }

    /// `DCM2_find_one_point_components(g, bond_type, lists, condition)` (0x76be10): [`Self::find_one_point_components`]
    /// with a `DCM2_d_node_condition`. `store_bonds_on_family` pushes only the bonds whose d node gives `true` for
    /// `condition` (slot 0 of the condition, before the test of the bond type). O(n + b), plus the conditions.
    pub(crate) fn find_one_point_components_with(
        &mut self,
        g: Id<GNode>,
        bond_type: u32,
        condition: DNodeCondition<'_, Self>,
    ) -> Vec<ComponentList> {
        let mut walk = OnePointWalk {
            bond_type,
            leveled: Vec::new(),
            components: Vec::new(),
            lists: Vec::new(),
        };
        self.find_one_point_splits(&mut walk, g, 1, None, None, condition);
        for &x in walk.leveled.iter().rev() {
            self.g_nodes[x].number = 0;
        }
        let mut components: Vec<Option<Component>> = walk.components.into_iter().map(Some).collect();
        walk.lists
            .into_iter()
            .flatten()
            .map(|(g, members)| ComponentList {
                g,
                components: members
                    .into_iter()
                    .map(|c| components[c].take().expect("a component is in one list"))
                    .collect(),
            })
            .collect()
    }

    /// `find_one_point_splits(g, bond_type, lists, stack, h_stack, g_stack, level, parent, tree, null)` (0x76b550):
    /// one level of [`Self::find_one_point_components`]. O(n + b) in the part of the graph from `g`.
    ///
    /// 1. A new list for the level at the tail of the list of lists, with `g` at +72.
    /// 2. [`Self::store_bonds_on_family_with`] with a new flag and the condition. Each node of the family, from the top of the g stack, loses
    ///    the flag and gets `level` in its int +48. It also goes on the stack of the walk.
    /// 3. For each bond from the top of the h stack: the d node of the tree edge (`tree`) and a renormalised d node
    ///    (slot 82, [`Self::d_directed`]) go to the next bond. A partner g node with the level 0 gets a new component (the
    ///    depth and the low level `level`, and the d node) at the head of the list. Then the recursion with the
    ///    partner, `level + 1`, the component, and the d node. A partner with a level that is lower than `level` (a
    ///    back edge) puts the d node on the stack of `parent`, and `parent` gets the lower low level. A partner with
    ///    the same level or a higher level gets nothing.
    /// 4. Each component of the list with a low level that is not its depth goes into `parent`
    ///    ([`Self::include_component`]). An empty list goes (slot 21, `DCM2_node::erase`).
    /// 5. With a parent component: each node of the family, from the top of the g stack, goes on its g stack.
    ///
    /// # Panics
    ///
    /// If a back edge or an include has no parent component. The original then reads through a null pointer. This
    /// cannot occur, because a node of the level 1 has no lower level.
    fn find_one_point_splits(
        &mut self,
        walk: &mut OnePointWalk,
        g: Id<GNode>,
        level: i32,
        parent: Option<usize>,
        tree: Option<Id<DNode>>,
        condition: DNodeCondition<'_, Self>,
    ) {
        let list = walk.lists.len();
        walk.lists.push(Some((g, Vec::new())));
        let mut family = Vec::new();
        let mut bonds = Vec::new();
        let mut flagged = BTreeSet::new();
        self.store_bonds_on_family_with(g, walk.bond_type, &mut flagged, &mut family, &mut bonds, condition);
        for &x in family.iter().rev() {
            self.g_nodes[x].number = level;
            walk.leveled.push(x);
        }
        while let Some(h) = bonds.pop() {
            let d = self.bonds[h].d_node;
            if Some(d) == tree || self.d_directed(d) {
                continue;
            }
            let pair = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            let partner = self.bonds[pair].g_node;
            let partner_level = self.g_nodes[partner].number;
            if partner_level != 0 {
                // A back edge to a node of a lower level goes on the component of the tree edge. A back edge to a
                // node of the same level or of a higher level gets nothing: the walk found it from the other end.
                if level > partner_level {
                    let p = parent.expect("a back edge to a lower level has the component of the tree edge");
                    let component = &mut walk.components[p];
                    component.d_nodes.push(d);
                    component.low = component.low.min(partner_level);
                }
                continue;
            }
            let c = walk.components.len();
            walk.components.push(Component {
                depth: level,
                low: level,
                d_nodes: vec![d],
                g_nodes: Vec::new(),
            });
            if let Some((_, members)) = walk.lists[list].as_mut() {
                members.insert(0, c);
            }
            self.find_one_point_splits(walk, partner, level + 1, Some(c), Some(d), condition);
        }
        // The walk of the circular list from the head visits each member one time, also when an include removes it.
        let members = walk.lists[list].as_ref().map_or_else(Vec::new, |(_, m)| m.clone());
        for c in members {
            if walk.components[c].low != walk.components[c].depth {
                let p = parent.expect("a component with a low level under its depth has a parent component");
                Self::include_component(walk, p, c);
                if let Some((_, m)) = walk.lists[list].as_mut() {
                    m.retain(|&x| x != c);
                }
            }
        }
        if walk.lists[list].as_ref().is_none_or(|(_, m)| m.is_empty()) {
            walk.lists[list] = None;
        }
        if let Some(p) = parent {
            walk.components[p].g_nodes.extend(family.iter().rev());
        }
    }

    /// `DCM2_component::include(this, other)` (0x76b2d0): each d node of `other`, from the top of its stack, goes on
    /// the stack of `this`, and then each g node the same. `this` gets the lower low level of the two. Then `other`
    /// goes (slot 21, `DCM2_node::erase`): the caller removes it from its list. O(d + g) in the nodes of `other`.
    fn include_component(walk: &mut OnePointWalk, this: usize, other: usize) {
        let mut moved = std::mem::replace(
            &mut walk.components[other],
            Component {
                depth: 0,
                low: 0,
                d_nodes: Vec::new(),
                g_nodes: Vec::new(),
            },
        );
        let target = &mut walk.components[this];
        while let Some(d) = moved.d_nodes.pop() {
            target.d_nodes.push(d);
        }
        while let Some(g) = moved.g_nodes.pop() {
            target.g_nodes.push(g);
        }
        target.low = target.low.min(moved.low);
    }

    /// `store_bonds_on_family(g, bond_type, h_stack, g_stack, flag, null)` (0x76afb0): if `g` has no flag, it gets the
    /// flag and goes on the g stack (`family`). Each bond of its list from the head with the bit `bond_type` in the
    /// property bits (+284) of its d node goes on the h stack (`bonds`). Then the parent (slot 48) and each split
    /// child (`DCM2_g_node::child`, 0x9b2eb0) get the same walk, with the same flag. O(b) in the bonds of the family.
    ///
    /// Slot 48 of a g node calls slot 3 (`parent`) of its split data (+112). The parent data
    /// (`DCM2_split_parent_data::parent`, 0x9b05f0) gives null, and the child data (0x5991b0) gives its +24. The port
    /// keeps them in [`crate::system::split_off::SplitNodes`]. The radius child of [`GNode::original`] has
    /// parent data, thus no parent. The port makes no `DCM2_clone_g_node`, whose slot 48 (0x2f5fc0) gives +528.
    #[cfg(test)]
    fn store_bonds_on_family(
        &self,
        g: Id<GNode>,
        bond_type: u32,
        flagged: &mut BTreeSet<Id<GNode>>,
        family: &mut Vec<Id<GNode>>,
        bonds: &mut Vec<Id<Bond>>,
    ) {
        self.store_bonds_on_family_with(g, bond_type, flagged, family, bonds, None);
    }

    /// `store_bonds_on_family(g, bond_type, h_stack, g_stack, flag, condition)` (0x76afb0): refer to
    /// `store_bonds_on_family`. With a condition, a bond goes on the h stack only if its d node gives `true` for the
    /// condition. O(b) in the bonds of the family, plus the conditions.
    fn store_bonds_on_family_with(
        &self,
        g: Id<GNode>,
        bond_type: u32,
        flagged: &mut BTreeSet<Id<GNode>>,
        family: &mut Vec<Id<GNode>>,
        bonds: &mut Vec<Id<Bond>>,
        condition: DNodeCondition<'_, Self>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        family.push(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if condition.is_some_and(|c| !c(self, d)) {
                continue;
            }
            let properties = self.d_nodes[d].properties;
            if (properties >> bond_type) & 1 != 0 {
                bonds.push(h);
            }
        }
        if let Some(parent) = self.split_parent(g) {
            self.store_bonds_on_family_with(parent, bond_type, flagged, family, bonds, condition);
        }
        // `DCM2_g_node::child(g, i)` for i = 0, 1, ... until null.
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            self.store_bonds_on_family_with(child, bond_type, flagged, family, bonds, condition);
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The property bits of the angle d nodes in the tests: only the bit 3.
    const ANGLE_ONLY: i32 = 8;

    /// The four lines of `c8_over_defined_rectangle` (5 to 8) with the PARALLEL 20 (5, 7), the PARALLEL 21 (6, 8),
    /// and the PERPENDICULAR 22 (5, 6), in the order of the scenario. Each d node has only the property bit 3. The
    /// result is (s, [l5, l6, l7, l8], [d20, d21, d22]).
    pub(crate) fn angle_lines() -> (System<TestApp>, [Id<GNode>; 4], [Id<DNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (5, Shape::Line([0.0, 0.05], [1.0, 0.0])),
            (6, Shape::Line([4.15, 0.0], [0.0, 1.0])),
            (7, Shape::Line([0.0, 2.05], [1.0, 0.0])),
            (8, Shape::Line([-0.05, 0.0], [0.0, 1.0])),
        ]);
        let dims = [
            (20, DType::Parallel, 0, 2),
            (21, DType::Parallel, 1, 3),
            (22, DType::Perpendicular, 0, 1),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, _, _)| (a, (t, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [5, 6, 7, 8].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"));
        let d = dims.map(|(a, _, g1, g2)| s.add_d(AppPtr::from_addr(a), g[g1], g[g2]).expect("an angle"));
        for x in d {
            s.d_nodes[x].properties = ANGLE_ONLY;
        }
        (s, g, d)
    }

    #[test]
    fn the_angle_tree_of_the_rectangle_gives_the_measured_components() {
        let (mut s, [l5, l6, l7, l8], [d20, d21, d22]) = angle_lines();
        let lists = s.find_one_point_components(l5, 3);
        let component = |depth, d, g| Component {
            depth,
            low: depth,
            d_nodes: vec![d],
            g_nodes: vec![g],
        };
        // The order that gdb measured in step 62 of c8_over_defined_rectangle.
        let expected = vec![
            ComponentList {
                g: l5,
                components: vec![component(1, d22, l6), component(1, d20, l7)],
            },
            ComponentList {
                g: l6,
                components: vec![component(2, d21, l8)],
            },
        ];
        assert_eq!(lists, expected);
        // The walk writes 0 again into the int +48.
        assert!([l5, l6, l7, l8].iter().all(|&g| s.g_nodes[g].number == 0));
        // The bond type 2 finds no bond: one empty list goes, and no list stays.
        assert!(s.find_one_point_components(l5, 2).is_empty());
    }

    #[test]
    fn a_loop_of_angles_gives_one_component() {
        let (mut s, [l5, l6, l7, l8], [d20, d21, d22]) = angle_lines();
        let app = AppPtr::from_addr(23);
        s.app.dimensions.insert(23, (DType::Perpendicular, 0.0));
        let d23 = s.add_d(app, l7, l8).expect("an angle");
        s.d_nodes[d23].properties = ANGLE_ONLY;
        let lists = s.find_one_point_components(l5, 3);
        // The walk goes 5 -> 7 (d20) -> 8 (d23) -> 6 (d21), and the back edge d22 from 6 to 5 gives the low level 1.
        // The components of the levels 3 and 2 go into the component of d20, the deepest first. From 5, the bond of
        // d22 goes to a node of a higher level and gets nothing.
        assert_eq!(lists.len(), 1);
        assert_eq!(lists[0].g, l5);
        let [component] = &lists[0].components[..] else {
            panic!("one component: {lists:?}");
        };
        assert_eq!((component.depth, component.low), (1, 1));
        assert_eq!(component.d_nodes, [d20, d21, d22, d23]);
        assert_eq!(component.g_nodes, [l8, l6, l7]);
        assert!([l5, l6, l7, l8].iter().all(|&g| s.g_nodes[g].number == 0));
    }

    #[test]
    fn the_family_of_a_node_includes_its_split_parent_and_children() {
        let (mut s, [l5, l6, l7, l8], _) = angle_lines();
        let (mut flagged, mut family, mut bonds) = (BTreeSet::new(), Vec::new(), Vec::new());
        s.store_bonds_on_family(l6, 3, &mut flagged, &mut family, &mut bonds);
        assert_eq!(family, [l6]);
        // The line 5 is the split parent of the lines 6 and 7: the walk from 6 goes to 5, and then to 7 (6 has the
        // flag).
        s.split_nodes.parent.insert(l6, l5);
        s.split_nodes.parent.insert(l7, l5);
        s.split_nodes.children.insert(l5, vec![l6, l7]);
        let (mut flagged, mut family, mut bonds) = (BTreeSet::new(), Vec::new(), Vec::new());
        s.store_bonds_on_family(l6, 3, &mut flagged, &mut family, &mut bonds);
        assert_eq!(family, [l6, l5, l7]);
        assert!(!family.contains(&l8));
    }
}
