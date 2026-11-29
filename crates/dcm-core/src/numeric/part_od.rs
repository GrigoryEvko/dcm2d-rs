//! The plan node of a partly over-defined subdiagram: `DCM2_part_od_sub_g_node` (0x218 bytes, constructor 0x3605f0),
//! and `DCM2_subdiagram::set_od_statuses_from_row_dependence` (0xac3570).
//!
//! `seek_numerical` (0x648f90) makes the node when `resolvable` gives the state 2 (`store_part_od_set` found
//! over-defined rows that do not cover the subdiagram). The node is a g node with no geometry (`NOT_GEOMETRY`) at the
//! head of `resolved_list`, and its subdiagram is at +528. The members go to the unresolvable list with the statuses
//! of the row dependence. In the port, the node is a [`GNode`] with a geometry of the kind
//! [`GeometryKind::NOT_GEOMETRY`], a null application pointer, and the subdiagram in [`GNode::part_od`].
//!
//! The vtable of the class (0xdb4b18) differs from the base `DCM2_g_node` only in the slots 0, 1 (the destructors),
//! 21 (`erase`, 0x35d060), 55 (`system`, which gives 1), 57, 58 (`computing_object_type`, which gives 4), 185
//! (`compute`, 0x35e0f0), and 186 (`restore_graph`, 0x35d720). Each other slot, for example `get_subdiagram`,
//! `numerical_g_node`, and `re_initialise`, is the base function. Thus the port keeps the subdiagram apart from the
//! subdiagram of a numeric node ([`GNode::subdiagram`]).
//!
//! Measured with `gdb` in the generated CAD model of the seed 1328 (step 41, `re_evaluate`): the third
//! `seek_numerical` of the decomposition (a2..a5 = 0100) gives the state 2 for the six members. After the constructor,
//! the node has the status 16 and no creation number, the members are in the unresolvable list in the reverse
//! sequence, each member and nine of the ten v records have the status 3, and one v record has the status 10.
//! `reset_for_compute` then gives the node the status 11 (`DCM2_g_node::reset_status`), and its compute gives 13.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::subdiagram::Subdiagram;
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::system::nodes::{Bond, FixedState, GNode, Geometry};
use crate::system::resolve::RESOLVED;
use crate::system::{Partition, System};

/// The key of option 10000 (`FCACHEING`).
const CACHEING: i32 = 10000;

/// The status 10 (`NOT_CHANGED`): the first step of `set_od_statuses_from_row_dependence` gives it to each node.
const NOT_CHANGED: i32 = 10;

/// The internal status 3: an over-defined node.
const OVER_DEFINED: i32 = 3;

/// The status 13 (`UNDER_DEF`) that the compute of the node writes.
const UNDER_DEF: i32 = 13;

/// The argument 2 of `collect_constraint_loops` in `set_od_statuses_from_row_dependence` (0xac3570).
const LOOPS_OF_DEPENDENCE_ROWS: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_part_od_sub_g_node::DCM2_part_od_sub_g_node(subdiagram, resolved, unresolvable, global, manager)`
    /// (0x3605f0) with the lists of `seek_numerical` (0x648f90, the decompiled lines 293 to 302). Return the new node.
    /// O(n + m) in the records and the rows.
    ///
    /// 1. The g node constructor (0x5e4ee0) with no geometry and the list `resolved` (+72): the node goes to the head
    ///    of the list. A node that is not a geometry gets no creation number, and the status of a new node is 16.
    /// 2. `DCM2_subdiagram::set_partially_overdefined(unresolvable)` (0xac3700): `move_to_list(unresolvable)`
    ///    ([`Self::subdiagram_move_to_list`]), then [`Self::set_od_statuses_from_row_dependence`] with `false`.
    /// 3. Each member gets the node as its computing object (+304, `set_computing_object`, 0x5e53a0).
    ///
    /// Unlike `DCM2_numerical_g_node`, the constructor writes no status, no undo flag, and no plan counter (+320).
    /// Slot 55 (`system`) of the node gives 1, thus the port gives the geometry the flag `internal`.
    ///
    /// The port stops by name at the second node of a system ([`System::part_od_nodes`]). In the generated models of
    /// the baseline 62001e16 that make a node, most sessions with more nodes diverge (47 CAD and 3 COMSOL models)
    /// and few agree (10 and 12). The measured causes are before the node (a member with the status 2 in the original,
    /// and the jiggled row dependence of `store_part_od_set`) and in the solves after the node (the public statuses of
    /// the members, and the transforms of a drag). In a system with a pattern, the port also stops at a renormalise r
    /// record of a subdiagram that is not single, because the port makes a radius row for it there
    /// ([`Self::renormalised_numerics_held`]).
    ///
    /// # Panics
    ///
    /// For the second node of a system and for a renormalise r record with a row (task N.7), if the partition has no
    /// unresolvable list, and for the panics of [`Self::set_od_statuses_from_row_dependence`].
    pub fn new_part_od_g_node(&mut self, p: Id<Partition>, subdiagram: Subdiagram) -> Id<GNode> {
        assert!(
            self.part_od_nodes == 0,
            "a second DCM2_part_od_sub_g_node (0x3605f0) of a system comes with task N.7: the solves after a partly \
             over-defined subdiagram diverge"
        );
        // The original makes no row for a renormalise r node of a subdiagram that is not single
        // (`r_allocate_matrix_row`), thus the statuses of `set_od_statuses_from_row_dependence` differ (measured with
        // `gdb` in the CAD model of the seed 16617: the record keeps 10, and the port gives 3). Only a system with a
        // pattern keeps the row (`renormalised_numerics_held`).
        let renormalised_row = !subdiagram.single
            && self.renormalised_numerics_held()
            && subdiagram.v.iter().any(
                |v| matches!(v.node, crate::system::nodes::VNode::R(r) if !self.r_allocate_matrix_row(r, &subdiagram)),
            );
        assert!(
            !renormalised_row,
            "the radius row of a renormalise r node (allocate_matrix_row, 0x940ed0, gives 0) in a partly over-defined \
             subdiagram of a system with a pattern comes with task N.7"
        );
        self.part_od_nodes += 1;
        let caching = self.globals.options.flag(CACHEING);
        let bonds = self.bond_lists.insert(NodeList::<Bond>::new());
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, caching);
        geometry.internal = true;
        let node = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(resolved), None);
        self.set_creation_number(node);
        let unresolvable = self.partitions[p]
            .plan
            .unresolvable
            .expect("the resolve stage makes the unresolvable list (+88) before seek_numerical");
        self.subdiagram_move_to_list(&subdiagram, unresolvable);
        self.set_od_statuses_from_row_dependence(&subdiagram, false);
        for r in &subdiagram.g {
            self.g_nodes[r.node].computing_object = Some(node);
        }
        self.g_nodes[node].part_od = Some(Box::new(subdiagram));
        node
    }

    /// `DCM2_subdiagram::set_od_statuses_from_row_dependence(propagate)` (0xac3570). O(n + m) in the records and the
    /// rows, and the cost of the walks with `propagate`.
    ///
    /// 1. Each member gets `set_g_node_status(10)` (0xaa3540), and each v record (the array +72, with the e records)
    ///    gets slot 232 with 10. [`Self::subdiagram_set_status`] with 10 gives the same writes: its slot 120 is the
    ///    base `allowed_to_overwrite_status` for a subdiagram that is not a last-chance subdiagram, and min(10, 11)
    ///    is 10.
    /// 2. `DCM2_row_list::set_od_statuses_from_row_dependence(+200)` (0x6dbdd0) of the row list +304, from its head:
    ///    a row with slot 31 (`included_in_matrix`, 0x6cecc0: a row number that is not negative) and a row number
    ///    that is not independent in the dependence +200 (slot 3) gets slot 408 ([`Self::row_set_overdefined`]).
    ///    Each row class of the slice has the base slot 31. An equation row of an e record is in the list at its
    ///    position ([`Subdiagram::equation_row_after`]), with its row number in [`Subdiagram::nl_rows`].
    /// 3. The same function for the inequality rows (+328): the slice has none.
    /// 4. With `collect_constraint_loops(2)`, each dependence row of the list +344 from its head: if each end of its
    ///    d node (slot 82, `my_dnode`; the g nodes of the first bond +120 and of its pair) has the status 3 or the
    ///    fixed state 0 (+140), slot 408 (`DCM2_dimension_row::set_overdefined`, 0x6d60f0) of the row.
    /// 5. With `propagate`: [`Self::propagate_overdef`] with the bond types 1 and 3.
    ///
    /// # Panics
    ///
    /// For a dependent equation row (`DCM2_equation_row::set_overdefined`, 0x6d1dd0, task N.7), for a subdiagram of
    /// the last chance, and for the panics of [`Self::row_set_overdefined`].
    pub fn set_od_statuses_from_row_dependence(&mut self, s: &Subdiagram, propagate: bool) {
        assert!(
            !s.last_chance,
            "set_od_statuses_from_row_dependence (0xac3570) of a last-chance subdiagram is not in the slice"
        );
        self.subdiagram_set_status(s, NOT_CHANGED);
        let dependent = |k: &i32| usize::try_from(*k).is_ok_and(|k| !s.dependence.independent(k));
        for (i, &number) in s.nl_rows.iter().enumerate() {
            assert!(
                !dependent(&number),
                "DCM2_equation_row::set_overdefined (0x6d1dd0) of the e record {i} in \
                 set_od_statuses_from_row_dependence (0xac3570) comes with task N.7"
            );
        }
        for row in s.rows.iter().rev() {
            if row.numbers.iter().any(dependent) {
                self.row_set_overdefined(s, row);
            }
        }
        let p = s.partition.expect("the subdiagram of seek_numerical has its partition");
        if self.collect_constraint_loops(p, LOOPS_OF_DEPENDENCE_ROWS) {
            for row in s.dependence_rows.iter().rev() {
                let [first, pair] = self.d_nodes[row.d].bonds;
                let ends = [self.bonds[first].g_node, self.bonds[pair].g_node];
                if ends
                    .iter()
                    .all(|&g| self.s_status(g) == OVER_DEFINED || self.g_nodes[g].fixed == FixedState::FIXED)
                {
                    self.dimension_row_set_overdefined(s, row.d);
                }
            }
        }
        if propagate {
            self.propagate_overdef(s, super::overdefined::CONCENTRIC_BONDS);
            self.propagate_overdef(s, super::overdefined::PARALLEL_BONDS);
        }
    }

    /// `DCM2_part_od_sub_g_node::compute(args)` (slot 185, 0x35e0f0). The result is `true`. O(n + m) and the cost of
    /// [`Self::set_od_statuses_from_row_dependence`].
    ///
    /// Slot 186 of the node is `DCM2_part_od_sub_g_node::restore_graph`, thus the compute runs its body inline
    /// ([`Self::part_od_restore_graph`]). Then, with `incremental` (the byte 2 of the arguments), the node gets the
    /// incremental mark ([`Self::mark_incremental`]).
    ///
    /// # Panics
    ///
    /// If the node has no subdiagram, and for the panics of [`Self::part_od_restore_graph`].
    pub fn part_od_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        self.part_od_restore_graph(g);
        if args.incremental {
            self.mark_incremental(g);
        }
        true
    }

    /// `DCM2_part_od_sub_g_node::restore_graph()` (slot 186, 0x35d720):
    /// [`Self::set_od_statuses_from_row_dependence`] with `false`, then the status 11 of the node becomes 13 (slot
    /// 232, `set_status(13, false)`). O(n + m).
    ///
    /// # Panics
    ///
    /// If the node has no subdiagram, and for the panics of [`Self::set_od_statuses_from_row_dependence`].
    pub fn part_od_restore_graph(&mut self, g: Id<GNode>) {
        let s = self.g_nodes[g]
            .part_od
            .take()
            .expect("a DCM2_part_od_sub_g_node holds its subdiagram (+528)");
        self.set_od_statuses_from_row_dependence(&s, false);
        self.g_nodes[g].part_od = Some(s);
        if self.s_status(g) == RESOLVED {
            self.set_g_status(g, UNDER_DEF);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::nodes_of;
    use crate::numeric::params::SubResolvabilityParameters;
    use crate::numeric::subdiagram::tests::circle_2_alone;

    /// The subdiagram of the call 3 of `o4_tangent_circles`, after `resolvable` marked its four rows, goes into a
    /// partly over-defined node: the node is at the head of `resolved_list` with the status 16, the circle goes to
    /// the unresolvable list with the status 3, and the compute writes 13 over the status 11. A second node stops.
    #[test]
    fn the_partly_over_defined_node_takes_the_members_out_of_the_plan() {
        let (mut s, mut sub, _) = circle_2_alone();
        let main = s.main;
        sub.partition = Some(main);
        let mut params = SubResolvabilityParameters([true, true, true, false, true, true, false]);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, false, None), 0);
        let unresolvable = s.g_lists.insert(NodeList::new());
        s.partitions[main].plan.unresolvable = Some(unresolvable);
        let c2 = sub.g[0].node;
        let records: Vec<_> = sub.v.iter().map(|v| v.node).collect();
        let node = s.new_part_od_g_node(main, sub.clone());
        let resolved = s.partitions[main].resolved;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, resolved)[0], node);
        assert_eq!(s.s_status(node), 16);
        assert!(s.geometry(node).is_not_geometry() && s.geometry(node).internal);
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unresolvable), [c2]);
        assert_eq!(s.g_nodes[c2].computing_object, Some(node));
        assert_eq!(s.s_status(c2), OVER_DEFINED);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert!(records.iter().all(|&v| match v {
            crate::system::nodes::VNode::D(d) => s.d_nodes[d].s_status[k] == OVER_DEFINED,
            crate::system::nodes::VNode::R(r) => s.r_nodes[r].s_status[k] == OVER_DEFINED,
        }));
        assert!(s.g_nodes[node].subdiagram.is_none() && s.g_nodes[node].part_od.is_some());
        let args = ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        s.set_g_status(node, RESOLVED);
        assert!(s.part_od_compute(node, &args));
        assert_eq!(s.s_status(node), UNDER_DEF);
        let second = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.new_part_od_g_node(main, sub)));
        assert!(second.is_err(), "the second node stops by name");
    }
}
