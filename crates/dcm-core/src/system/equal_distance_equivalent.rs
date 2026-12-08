//! `DCM2_prune_equivalent_equal_distances(unknown_list)` (0x8c5a60), the first rule of
//! `DCM2_prune_equal_distance_consistencies` (0x8d0f00): two internal equal distances between the same two type
//! classes measure the same distance, thus the rule merges their equal sizes and prunes the second one.
//!
//! The `gdb` probe of task C.1ne found the rule active in the `matrix` seed 106.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode};
use super::type_classes::{GComp, TypeClass};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::status::NodeStatus;

/// `true` for the geometry types of the walk of the rule: a point, a line, a circle (the types 0, 1, and 2), and a
/// circle of a fixed radius (12).
fn walked_kind(kind: GeometryKind) -> bool {
    kind.0 == 12 || (0..=2).contains(&kind.0)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_equivalent_equal_distances(unknown_list)` (0x8c5a60) for the partition `p`. The result is the count
    /// of the prunes. O(n·i²) in the nodes of the unknown list and the bond items of their type classes.
    ///
    /// With no node in the unknown list, or without `use_type_classes` (the manager globals byte +16, option 1038100,
    /// or option 10510 more than 0), the result is 0. Else the walk of the unknown list from the head takes each point,
    /// line, or circle (the types 0, 1, 2, and 12). Its type class C (`DCM2_g_node::type_class`) must exist, must
    /// not be contradicted (`includes_contradiction`), and must not be in the flagged classes F. C goes into F. Then
    /// the walk reads the bond items of C (the list +104, from the head), with a new set P of d nodes:
    ///
    /// 1. An item whose partner item (+80) is at a geometry of a different type is ignored.
    /// 2. An item whose d node D1 is passive (slot 106) stops the walk of C.
    /// 3. A D1 in P, or a D1 that is not an internal equal distance, is ignored. The class K of the partner item must
    ///    not be contradicted and not be in F, else the item is ignored.
    /// 4. Each next item of C (to the end of the list) with a d node D2: a passive D2 ends the inner walk. A D2 that is
    ///    an internal equal distance whose partner item is in K, and for which
    ///    `calculate_relative_measuring_definition(D1 handler, D2, &state, true, 1)` gives the code 4 or 6, that is
    ///    not in P, and with an equal size of D1 or of D2 that is not unmovable (slot 94 with 0): if the two equal
    ///    sizes have different classes (+544), slot 368 of the equal size of D1 (`DCM2_equal_dist::make_equal(es2,
    ///    null, null)`) merges them. D2 goes into P. With `collect_constraint_loops(1)`, a constraint loop of D1 and
    ///    D2.
    ///
    /// At the end of the walk of C (also after a stop), each d node of P, from the last push, gets slot 58
    /// (`prune(14)`). A prune with the result `true` adds 1.
    ///
    /// The byte +48 of each equal distance handler is 1 in the port (`set_same_sign_as_size` stops by name), thus the
    /// argument a4 of `calculate_relative_measuring_definition` is 1.
    ///
    /// # Panics
    ///
    /// For the stops of `calculate_relative_measuring_definition`, `equal_dist_make_equal`, and `prune_d_node`.
    pub(crate) fn prune_equivalent_equal_distances(&mut self, p: Id<Partition>) -> i32 {
        let unknown = crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if unknown.is_empty() || !self.use_type_classes() {
            return 0;
        }
        let mut flagged: HashSet<Id<TypeClass>> = HashSet::new();
        let mut count = 0;
        for g in unknown {
            if !walked_kind(self.geometry(g).kind) {
                continue;
            }
            let Some(class) = self.equivalent_walk_class(g) else {
                continue;
            };
            if self.type_classes.class(class).includes_contradiction() || !flagged.insert(class) {
                continue;
            }
            let pruned = self.equivalent_walk(p, class, &flagged);
            for d in pruned.into_iter().rev() {
                if self.prune_d_node(d, NodeStatus::Pruned) {
                    count += 1;
                }
            }
        }
        count
    }

    /// `DCM2_g_node::type_class()` (0xb39120) of `g`: the class of the component of its geometry type. O(1).
    fn equivalent_walk_class(&self, g: Id<GNode>) -> Option<Id<TypeClass>> {
        self.node_class(g, GComp::of_kind(self.geometry(g).kind))
    }

    /// The walk of the bond items of the class `class` in [`Self::prune_equivalent_equal_distances`]: the d nodes
    /// to prune, in the sequence of their pushes. O(i²) in the items of the class.
    fn equivalent_walk(
        &mut self,
        p: Id<Partition>,
        class: Id<TypeClass>,
        flagged: &HashSet<Id<TypeClass>>,
    ) -> Vec<Id<DNode>> {
        let items = self.type_classes.class(class).items.clone();
        let mut pruned: Vec<Id<DNode>> = Vec::new();
        for (i, &t) in items.iter().enumerate() {
            let Some(item) = self.type_classes.item(t).cloned() else {
                continue;
            };
            let Some(partner) = item.partner.and_then(|q| self.type_classes.item(q).cloned()) else {
                continue;
            };
            if !walked_kind(self.geometry(self.bonds[partner.bond].g_node).kind) {
                continue;
            }
            let d1 = self.bonds[item.bond].d_node;
            if self.d_passive(d1) {
                break;
            }
            if pruned.contains(&d1) || !self.an_internal_equal_distance(d1) {
                continue;
            }
            let k = partner.class;
            if self.type_classes.class(k).includes_contradiction() || flagged.contains(&k) {
                continue;
            }
            for &u in &items[i + 1..] {
                let Some(next) = self.type_classes.item(u).cloned() else {
                    continue;
                };
                let d2 = self.bonds[next.bond].d_node;
                if self.d_passive(d2) {
                    break;
                }
                let same_class = next
                    .partner
                    .and_then(|q| self.type_classes.item(q))
                    .is_some_and(|q| q.class == k);
                if !self.an_internal_equal_distance(d2) || !same_class {
                    continue;
                }
                let code = self
                    .calculate_relative_measuring_definition(d1, d2, true, 1, false)
                    .code;
                let (Some(s1), Some(s2)) = (self.equal_size_of_d(d1), self.equal_size_of_d(d2)) else {
                    continue;
                };
                if code & !2 != 4 || pruned.contains(&d2) || (self.unmovable(s1) && self.unmovable(s2)) {
                    continue;
                }
                if self.equal_size(s1).class != self.equal_size(s2).class {
                    let _ = self.equal_dist_make_equal(s1, s2, None, None);
                }
                pruned.push(d2);
                if self.collect_constraint_loops(p, 1) {
                    self.partitions[p].plan.zero_triangle_loops.push(vec![d1, d2]);
                }
            }
        }
        pruned
    }
}
