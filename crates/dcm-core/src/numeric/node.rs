//! The plan node of a numeric solve: `DCM2_numerical_g_node` (0x218 bytes, constructor 0x360200) and
//! `DCM2_subdiagram::resolve(resolved, unknown)` (0x75ea10).
//!
//! `seek_numerical` (0x648f90) makes the node when `resolvable` gives the state 1. The node is a g node with no
//! geometry (`NOT_GEOMETRY`) and with the subdiagram at +528. In the port, the node is a [`GNode`] with a geometry of
//! the kind [`GeometryKind::NOT_GEOMETRY`] and a null application pointer. [`GNode::subdiagram`] holds the
//! subdiagram, and [`GNode::computing_object`] of each member points to the node.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::subdiagram::{Subdiagram, VRecord};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::system::drag_compute::G_INCREMENTAL;
use crate::system::nodes::{Bond, DNode, GNode, Geometry, VNode};
use crate::system::resolve::RESOLVED;
use crate::system::{Partition, System};

/// The bit 0x8000 of the d node flags (+296) that `DCM2_d_node::numerical_resolve` (0x413b50) sets.
pub const D_NUMERICALLY_RESOLVED: u32 = 0x8000;

/// The key of option 10000 (`FCACHEING`).
const CACHEING: i32 = 10000;

/// The status 13 (`UNDER_DEF`) that `restore_graph` (0x35e180) writes.
const UNDER_DEF: i32 = 13;

impl<F: Application> System<F> {
    /// `DCM2_numerical_g_node::DCM2_numerical_g_node(subdiagram, resolved)` (0x360200) and the two writes of
    /// `seek_numerical` (0x648f90, the decompiled lines 358 to 363) after it. Return the new node. O(n) in the
    /// members.
    ///
    /// 1. The g node constructor (0x5e4ee0) with no geometry and the list `resolved`: the node goes to the head of the
    ///    list. A node that is not a geometry gets no creation number.
    /// 2. Each member gets the node as its computing object (+304).
    /// 3. The node gets the status 11. The decompiled text gives `NOT_CONSISTENT_PENDING|NOT_RESOLVABLE`, that is
    ///    9 | 2 = 11 (`RESOLVED`).
    /// 4. `set_undo_for_dynamic(false, false, true)` (slot 75, `System::set_g_undo_for_dynamic_with`) of each member
    ///    and `set_undo_for_dynamic(false)` (slot 114, 0x416690) of each v node. The v node function changes only the
    ///    undo flag (+24) of the help objects (`System::set_v_undo_for_dynamic`). A set member also clears the flags of
    ///    its members and of its split sets (0x964820). For a geometry with none of the type bits 0xA703800, the g node
    ///    function calls slot 41 of the geometry with `false`: `DCM2_copy_geometry::set_undo_for_dynamic` (0x5b0440)
    ///    clears the bit 0 of the flag word +372.
    /// 5. `seek_numerical` writes the plan counter of the partition (+2524) into +320 of the node, and adds 1 to the
    ///    counter.
    ///
    /// Slot 55 (`system`) and slot 57 (`non_application_node`) of the node are `DCM2_part_od_sub_g_node` functions
    /// (0x35c7b0, 0x35c7c0) that give 1. The port gives the geometry of the node the flag `internal`, thus
    /// [`System::system_node`] gives `true`, the output sends no status of the node, and `clean_up_nodes` erases it.
    pub fn new_numerical_g_node(&mut self, p: Id<Partition>, subdiagram: Subdiagram) -> Id<GNode> {
        let node = self.new_numerical_g_node_without_sequence(p, subdiagram);
        self.take_plan_sequence(p, node);
        node
    }

    /// The plan counter of the partition `p` (+2524) goes into +320 of `node`, and the counter increases by 1: the
    /// writes of `seek_numerical` (0x648f90) after the constructor, and of `locally_numerical_resolve` (0x903b00)
    /// after the resolve. O(1).
    pub fn take_plan_sequence(&mut self, p: Id<Partition>, node: Id<GNode>) {
        let partition = &mut self.partitions[p];
        self.g_nodes[node].sequence = partition.plan_counter;
        partition.plan_counter += 1;
    }

    /// The steps 1 thru 4 of [`Self::new_numerical_g_node`]: `DCM2_numerical_g_node(subdiagram, resolved)` (0x360200)
    /// with no write of the plan counter. Return the new node. O(n) in the members.
    pub fn new_numerical_g_node_without_sequence(&mut self, p: Id<Partition>, subdiagram: Subdiagram) -> Id<GNode> {
        let caching = self.globals.options.flag(CACHEING);
        let bonds = self.bond_lists.insert(NodeList::<Bond>::new());
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, caching);
        geometry.internal = true;
        let node = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(resolved), None);
        self.set_creation_number(node);
        for r in &subdiagram.g {
            self.g_nodes[r.node].computing_object = Some(node);
        }
        self.set_g_status(node, RESOLVED);
        for r in &subdiagram.g {
            self.set_g_undo_for_dynamic_with(r.node, false, true);
        }
        for r in &subdiagram.v {
            self.set_v_undo_for_dynamic(r.node, false);
        }
        self.g_nodes[node].subdiagram = Some(Box::new(subdiagram));
        node
    }

    /// `DCM2_subdiagram::resolve(resolved, unknown)` (0x75ea10): the members and their d nodes become a part of the
    /// plan. `node` is the numeric node that holds the subdiagram. O(n + m) in the members and the v records.
    ///
    /// The steps, in sequence:
    ///
    /// 1. [`Self::resolve_numerically`] of each member.
    /// 2. For each v record, in the sequence of the v array ([`Subdiagram::v_array`]): if slot 122 (`is_a_minimum`)
    ///    of the d node is not the base function and gives `true`, `set_minimize(true)` (0xaa92d0) sets the byte
    ///    +356. Then [`Self::numerical_resolve`] and [`Self::numerical_passify_all_active`]. A star d node of a pattern
    ///    and an r node go to [`Self::numerical_resolve_star_or_r`]. An e record gets [`Self::e_numerical_resolve`]
    ///    and [`Self::e_numerical_passify_all_active`] (slot 122 of an e node is the base function).
    /// 3. Each member goes to the head of `resolved` (slot 20, `move_to_list`).
    /// 4. For each v record: `numerical_move_dependent` (0x3fe820) does nothing without an equal size (d +288). With
    ///    one, an equal size that does not have the status 11 gets slot 369 ([`Self::move_equal_v_dependent`]). For a
    ///    renormalised d node (0x3fe2a0) it is `move_dependent` ([`Self::renormalised_move_dependent`] and
    ///    [`Self::renormalised_v_record`]). Then [`Self::numerical_move_supports`]. A star d node of a pattern and an r node go to
    ///    [`Self::numerical_move_supports_star_or_r`]. An e record gets [`Self::e_numerical_move_supports`].
    /// 5. The renormalised d nodes with no v record (+96, refer to `member_d_hit`), in two loops. The first loop gives
    ///    each d node `numerical_resolve` or only the status 11 ([`Self::renormalised_partner_fixed`]), then
    ///    [`Self::numerical_passify_all_active`]. The second loop gives each d node `move_dependent` (with the same
    ///    test), then [`Self::numerical_move_supports`].
    /// 6. A member with an offset node (`DCM2_g_node_data::offset_node`, 0x2813e0) or with offsets goes to
    ///    `move_now_resolvable_tree_to_unknown_list` ([`Self::move_now_resolvable_tree_to_unknown_list`]) with the
    ///    base of its offset tree (slot 13 of the node data, [`Self::offset_root`]).
    /// 7. The function deletes the rows of the list +304. It subtracts the sum of their `constraint_decrement` (slot 72,
    ///    0x6cf9d0, which gives 0 for each row) from +2452 of the partition, which the port does not keep. The list
    ///    +344 has no item in the port.
    /// 8. `estimate_size` and `re_order_nodes` again.
    /// 9. The manager adds the degree of singularity (dword 652, +2608) and [`Self::n_constraints_correction`] to its
    ///    +2376 and +2384. The port keeps no such fields, because no function of the decompiled text reads them. The
    ///    test `resolve_more_with_the_numeric_node_agrees` measures the degree 0 and the corrections 0 in the two
    ///    scenarios. The mark of the mode 3 of `remove_overconstraining_equation` gives a correction that is not 0.
    ///
    /// # Panics
    ///
    /// If `node` has no subdiagram. Also as the slots of the d nodes.
    pub fn subdiagram_resolve(
        &mut self,
        p: Id<Partition>,
        node: Id<GNode>,
        resolved: Id<NodeList<GNode>>,
        unknown: Id<NodeList<GNode>>,
    ) {
        let s = self.g_nodes[node]
            .subdiagram
            .take()
            .expect("subdiagram_resolve (0x75ea10) needs the subdiagram of a numeric node");
        let mut s = *s;
        let members: Vec<Id<GNode>> = s.g.iter().map(|r| r.node).collect();
        let records = s.v_array();
        let fixed: Vec<Id<GNode>> = s.fixed.iter().map(|r| r.node).collect();
        for &g in &members {
            self.resolve_numerically(g, unknown, &fixed);
        }
        for &record in &records {
            let v = match record {
                VRecord::V(v) => v,
                VRecord::E(e) => {
                    self.e_numerical_resolve(e);
                    self.e_numerical_passify_all_active(e);
                    continue;
                }
            };
            if self.numerical_resolve_star_or_r(&s, v) {
                continue;
            }
            let VNode::D(d) = v else {
                unreachable!("an r node record goes to numerical_resolve_star_or_r")
            };
            if self.is_a_minimum(d) {
                s.minimum = true;
            }
            self.numerical_resolve(d);
            self.numerical_passify_all_active(&s, d);
        }
        for &g in &members {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(resolved), None);
        }
        for &record in &records {
            let v = match record {
                VRecord::V(v) => v,
                VRecord::E(e) => {
                    // Slot 101 of an e node is the empty `DCM2_v_node::numerical_move_dependent` (0xb85420).
                    self.e_numerical_move_supports(p, e, unknown);
                    continue;
                }
            };
            if self.numerical_move_supports_star_or_r(p, &s, v, unknown) {
                continue;
            }
            let VNode::D(d) = v else {
                unreachable!("an r node record goes to numerical_move_supports_star_or_r")
            };
            // Slot 101 of a `DCM2_renormalise_d_node` (0x3fe2a0) is its slot 63, `move_dependent` (0x3fe920).
            if self.renormalised_v_record(d) {
                self.renormalised_move_dependent(p, d, unknown);
            } else if self.an_internal_equal_dimension(d) {
                // `DCM2_d_node::numerical_move_dependent` (0x3fe820) with an equal handler (+288): slot 369 of the
                // equal size of slot 77 (`move_equal_v_dependent`), if the size does not have the status 11.
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal dimension has its equal size");
                if self.s_status(size) != RESOLVED {
                    self.move_equal_v_dependent(p, d, unknown);
                }
            }
            self.numerical_move_supports(p, &s, d, unknown);
        }
        // The renormalised d nodes with no v record (+96, +104): first the resolve and the passify of each, then the
        // moves of each.
        for &d in &s.renormalised {
            if self.renormalised_partner_fixed(&s, d) {
                self.numerical_resolve(d);
            } else {
                self.set_d_status(d, RESOLVED);
            }
            self.numerical_passify_all_active(&s, d);
        }
        for &d in &s.renormalised {
            if self.renormalised_partner_fixed(&s, d) {
                self.renormalised_move_dependent(p, d, unknown);
            }
            self.numerical_move_supports(p, &s, d, unknown);
        }
        // The members from the index 0 of the array +56: an offset node or a node with offsets moves the base of its
        // offset tree (slot 13 of the node data) with the tree.
        for &g in &members {
            if self.g_nodes[g].offset_parent.is_some() || !self.g_nodes[g].offsets.is_empty() {
                let base = self.offset_root(g);
                self.move_now_resolvable_tree_to_unknown_list(p, base, unknown);
            }
        }
        s.rows.clear();
        self.estimate_size_in_view_mode(&mut s);
        self.re_order_nodes(&mut s);
        // The manager adds the correction to its +2384. No reader of +2376 or +2384 is in the decompiled text.
        let _ = self.n_constraints_correction(&s);
        self.g_nodes[node].subdiagram = Some(Box::new(s));
    }

    /// `DCM2_g_node::resolve_numerically(subdiagram, unknown)` (slot 260, 0x5f3bd0) of a member. O(1), plus
    /// [`Self::move_regenerated_parametric`].
    ///
    /// The node gets the status 11 (slot 29). `remove_depth` (0x35bf70) acts only on a node with a depth (+448) more
    /// than 0: none in the slice. `DCM2_roots::override_values(-1)` (0x9480a0) writes −1 into each root value, thus
    /// the root number becomes −1, and `DCM2_g_node::compute` skips the member.
    ///
    /// For the types 4 to 6, a node that is not a regenerated parametric (`a_regenerated_parametric(false)`) gives its
    /// original (slot 62) to `move_regenerated_parametric(unknown)` ([`Self::move_regenerated_parametric`]). A
    /// regenerated parametric (a spline with its control points, for example) does nothing more.
    ///
    /// A set node of the application (the types 7 thru 10) has its own slot 260 (`DCM2_set_g_node::resolve_numerically`,
    /// 0x964d10), refer to `set_resolve_numerically`. `fixed` holds the nodes of the fixed neighbour records of
    /// the subdiagram (the array +88).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::a_regenerated_parametric`] and [`Self::move_regenerated_parametric`].
    pub fn resolve_numerically(&mut self, g: Id<GNode>, unknown: Id<NodeList<GNode>>, fixed: &[Id<GNode>]) {
        if self.g_nodes[g].app_set.is_some() {
            self.set_resolve_numerically(g, fixed);
        }
        // `DCM2_pgm_loop_hub_g_node::resolve_numerically` (slot 260, 0x83cd80) writes the case 4 (+640) first.
        if let Some(data) = self.g_nodes[g].pgm_hub.as_deref_mut() {
            data.case = 4;
        }
        self.set_g_status(g, RESOLVED);
        self.set_root_number_all(g, -1);
        let kind = self.geometry(g).kind.0;
        if (4..=6).contains(&kind) && !self.a_regenerated_parametric(g, false) {
            let original = self.split_original(g);
            self.move_regenerated_parametric(original, unknown);
        }
    }

    /// The steps of `DCM2_set_g_node::resolve_numerically(subdiagram, unknown)` (slot 260, 0x964d10) of the set `set`
    /// before the base function. `fixed` holds the nodes of the fixed neighbour records of the subdiagram. O(m · b) in
    /// the members and their bonds.
    ///
    /// 1. An auto-reset flag goes onto the node of each fixed neighbour record (`set_flag_on_gnodes(flag, true, false,
    ///    false)`, 0xaaf760: slot 18 `set_flag` of each node, which no set class overrides).
    /// 2. Each member with no flag, from the head of the member list (slot 26), gets slot 29 (`set_status(11,
    ///    false)`) and `remove_depth` (no member has a depth +448 in the port). For a set of the type 10, the r node of
    ///    each radius bond of the member (+176, the count +16) also gets slot 29 with 11.
    /// 3. `DCM2_g_node::resolve_between_fixed_bonds` (0x904ac0) of each member: each bond of its list (also the passive
    ///    bonds) whose d node has the bit 1 of +296 gives the d node the status 11.
    ///
    /// Measured with `gdb` in the `pgm` seed 500: the rigid spline of a loop is a member of a set of the type 10, and
    /// the numeric resolve of the set in the internal evaluate of slot 70 gives the spline the status 11 (the stack
    /// `DCM2_subdiagram::resolve`, `seek_numerical`). Without this step the spline kept the status 1, thus its stored
    /// statuses and the internal status after `internal_undo` differed (slot 142 gave 1 in place of 9).
    fn set_resolve_numerically(&mut self, set: Id<GNode>, fixed: &[Id<GNode>]) {
        /// Bit 1 of the flag word +296 of a d node: a bond between fixed geometries
        const D_BETWEEN_FIXED: u32 = 2;
        let members = self.set_members(set);
        let radii = self.geometry(set).kind.0 == 10;
        for &m in &members {
            if fixed.contains(&m) {
                continue;
            }
            self.set_node_status(m, RESOLVED);
            if radii && let Some(list) = self.g_nodes[m].radius_bonds {
                let count = usize::try_from(self.g_nodes[m].radius_bond_counts.0[0]).unwrap_or(0);
                let bonds = crate::model::list::nodes_of(&self.radius_bonds, &self.radius_bond_lists, list);
                for h in bonds.into_iter().take(count) {
                    let r = self.radius_bonds[h].r_node;
                    self.set_r_status(r, RESOLVED);
                }
            }
        }
        for &m in &members {
            let list = self.g_nodes[m].bonds;
            for h in crate::model::list::nodes_of(&self.bonds, &self.bond_lists, list) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 {
                    self.set_d_status(d, RESOLVED);
                }
            }
        }
    }

    /// `DCM2_g_node::move_regenerated_parametric(list)` (0x7965e0) of `g`. O(n) in the descendants of `g`, plus the
    /// resolve tests.
    ///
    /// If `g` is a regenerated parametric (`a_regenerated_parametric(false)`) and its graph node (the set of a member)
    /// gives a code that is not 0 for slot 165 (`resolvable(null, null, true, null)`, [`Self::resolvable_code`]), the
    /// graph node goes to the head of `list` (slot 20). Else each split child of `g` (`child(k)` from the index 0)
    /// with an internal status that is not 11 gets the same function.
    pub fn move_regenerated_parametric(&mut self, g: Id<GNode>, list: Id<NodeList<GNode>>) {
        if self.a_regenerated_parametric(g, false) {
            let graph = self.graph_node(g);
            if self.resolvable_code(graph) != 0 {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, graph, Some(list), None);
                return;
            }
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for c in children {
            if self.s_status(c) != RESOLVED {
                self.move_regenerated_parametric(c, list);
            }
        }
    }

    /// `DCM2_d_node::numerical_resolve(11, subdiagram)` (slot 99, 0x413b50). O(1).
    ///
    /// With an equal handler (d +288: an internal distance or an internal d node of an equal derivative), the d node
    /// gets the status 11, then `DCM2_equal_size::numerical_equal_d_resolved(d, s)` (0x482b60) of its equal size
    /// (slot 77): the hes node becomes passive and gets the plan sequence counter ([`Self::equal_d_resolved`]).
    ///
    /// Without an equal size (d +288), the d node gets the status 11 and the bit 0x8000 of +296. Only without a
    /// variable (d +128 is null), `free_subgraph` (slot 61) runs. The base function (0x400cc0), without an equal size,
    /// passifies the cf node at +128 of a d node with the status 11, which is null on this path. For the type 46, the
    /// function first reads `DCM2_g_node::parameter_node` of the first end, and a parameter node with +248 = 0 skips
    /// the passify: thus the type 46 also gives no change. A renormalised d node has its own slot 61
    /// ([`Self::renormalised_free_subgraph`], 0x3fe470): its byte +320 becomes 0, and the one other active member of
    /// its ring gets the prune (refer to [`Self::renormalised_v_record`]).
    ///
    /// Measured with `gdb` in the generated COMSOL model of seed 10238 (step 972): `process_members` moves the two
    /// renormalised d nodes of the numeric subdiagram (20 v records) to the v array. In `DCM2_subdiagram::resolve`,
    /// their `move_dependent` puts the ends of their partners into `unknown_list` (the lines 85, 119, 1, and 8). The
    /// resolve of these nodes then follows, with no other `subdiagram_decomposition`.
    pub fn numerical_resolve(&mut self, d: Id<DNode>) {
        self.set_d_status(d, RESOLVED);
        if self.an_internal_equal_dimension(d) {
            // `DCM2_equal_size::numerical_equal_d_resolved(d, s)` (0x482b60) of slot 77: the same steps as
            // `equal_d_resolved`.
            self.equal_d_resolved(d);
            return;
        }
        self.d_nodes[d].flags |= D_NUMERICALLY_RESOLVED;
        if self.renormalised_v_record(d) && self.v_variable_g(VNode::D(d)).is_none() {
            self.renormalised_free_subgraph(d);
        }
    }

    /// The test of `DCM2_subdiagram::resolve` (0x75ea10, decompiled lines 114 to 129 and 141 to 155) for the
    /// renormalised d node `d` of the list +96 of `s`: `true` if the constructor flag (+176, [`Subdiagram::single`]) is
    /// clear and the two ends of the partner (slot 162, `renormalise_partner`: +312) are fixed (+140 is 0). The ends
    /// are the g nodes of the first bond (+120) of the partner and of its pair (+64). O(log d) in the renormalised d
    /// nodes.
    ///
    /// With `true`, the d node gets `numerical_resolve(11, s)` (slot 99) and `numerical_move_dependent` (slot 101,
    /// 0x3fe2a0: `move_dependent`). With `false`, it gets only `set_status(11, 0)` (slot 29). In the two cases, slot
    /// 100 (`numerical_passify_all_active`) and slot 102 (`numerical_move_supports`) follow.
    ///
    /// Measured with `gdb` in the CAD model of the seed 38445 (size 30): a subdiagram with 12 members, 6 v records,
    /// and 7 renormalised d nodes. One d node gets `numerical_resolve` and `move_dependent`, and six get only the
    /// status.
    ///
    /// # Panics
    ///
    /// If `d` is not a renormalised d node.
    #[must_use]
    pub fn renormalised_partner_fixed(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        if s.single {
            return false;
        }
        let partner = self.split_nodes.renormalised[&d].partner;
        let first = self.d_nodes[partner].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        [first, pair]
            .into_iter()
            .all(|h| self.g_nodes[self.bonds[h].g_node].fixed.0 == 0)
    }

    /// `true` if the v record of the d node `d` gets the slots of a `DCM2_renormalise_d_node` in
    /// `DCM2_subdiagram::resolve` (0x75ea10): `free_subgraph` (0x3fe470) and `move_dependent` (0x3fe920). O(log d) in
    /// the renormalised d nodes.
    #[must_use]
    pub fn renormalised_v_record(&self, d: Id<DNode>) -> bool {
        self.split_nodes.renormalised.contains_key(&d)
    }

    /// `DCM2_d_node::numerical_passify_all_active(subdiagram)` (slot 100, 0x3ff510). O(n) in the members.
    ///
    /// The bond of each end whose graph node (`DCM2_h_node::graph_node`, 0x61db60: the set of a member) is not a member
    /// (`contains(g, false, true)`, 0xaafea0) becomes passive. Thus the bond of a fixed neighbour becomes passive, and
    /// the bond of a member stays active. Then, if the d node has a variable (`variable_g`) that is not a member, the cf
    /// node (+128) becomes passive (`DCM2_ap_node::passify`).
    ///
    /// In `x2_comsol_params` (step 130) the variable of the DISTANCE 47 is a member of the local subdiagram of the
    /// point 9, thus its cf node stays active.
    ///
    /// # Panics
    ///
    /// For a variable that is not a member: the passify of the cf node comes with task N.3.
    pub fn numerical_passify_all_active(&mut self, s: &Subdiagram, d: Id<DNode>) {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        for h in [first, pair] {
            let g = self.graph_node(self.bonds[h].g_node);
            if !self.contains_member(s, g) {
                self.passify_bond(h);
            }
        }
        assert!(
            self.v_variable_g(VNode::D(d))
                .is_none_or(|v| self.contains_member(s, v)),
            "the passify of the cf node of a variable that is not a member (numerical_passify_all_active, 0x3ff510) \
             comes with task N.3"
        );
    }

    /// `DCM2_d_node::numerical_move_supports(subdiagram, unknown)` (slot 102, 0x3ff5d0). O(n) in the members.
    ///
    /// The graph node of each end (`DCM2_h_node::graph_node`, 0x61db60: the set of a member) that is not a member goes
    /// to `move_now_resolvable_to_unknown_list` (slot 177, 0x909200). Then a variable of the d node (`variable_g`) that
    /// is not a member goes to slot 177 of the variable.
    ///
    /// Measured with `gdb` in the wide seed 7007: the spline and a control point of an internal rigid set stay in the
    /// set, and the set goes to the unknown list.
    ///
    /// # Panics
    ///
    /// For a variable that is not a member: slot 177 of a variable g node comes with task N.3.
    pub fn numerical_move_supports(
        &mut self,
        p: Id<Partition>,
        s: &Subdiagram,
        d: Id<DNode>,
        unknown: Id<NodeList<GNode>>,
    ) {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        for h in [first, pair] {
            let g = self.graph_node(self.bonds[h].g_node);
            if !self.contains_member(s, g) {
                self.move_now_resolvable_to_unknown_list(p, g, unknown);
            }
        }
        assert!(
            self.v_variable_g(VNode::D(d))
                .is_none_or(|v| self.contains_member(s, v)),
            "slot 177 of a variable that is not a member (numerical_move_supports, 0x3ff5d0) comes with task N.3"
        );
    }

    /// `DCM2_e_node::numerical_resolve(11, subdiagram)` (slot 99, 0x458150): slot 29 (`set_status(11, 0)`). O(1).
    pub fn e_numerical_resolve(&mut self, e: Id<crate::system::e_node::ENode>) {
        self.set_e_status(e, RESOLVED);
    }

    /// `DCM2_e_node::numerical_passify_all_active(subdiagram)` (slot 100, 0x4584f0): each term of the stack (+240)
    /// whose g node does not have the status 11 (`DCM2_s_node::status`) becomes passive (`DCM2_ap_node::passify`).
    /// O(t).
    pub fn e_numerical_passify_all_active(&mut self, e: Id<crate::system::e_node::ENode>) {
        for index in 0..self.e_nodes[e].terms.len() {
            let g = self.e_nodes[e].terms[index].variable;
            if self.s_status(g) != RESOLVED {
                self.set_term_cf_passive(e, index, true);
            }
        }
    }

    /// `DCM2_e_node::numerical_move_supports(subdiagram, unknown)` (slot 102, 0x458440): each g node of a term of
    /// the stack (+240) that does not have the status 11 gets slot 177 (`move_now_resolvable_to_unknown_list`). O(t).
    pub fn e_numerical_move_supports(
        &mut self,
        p: Id<Partition>,
        e: Id<crate::system::e_node::ENode>,
        unknown: Id<NodeList<GNode>>,
    ) {
        for index in 0..self.e_nodes[e].terms.len() {
            let g = self.e_nodes[e].terms[index].variable;
            if self.s_status(g) != RESOLVED {
                self.move_now_resolvable_to_unknown_list(p, g, unknown);
            }
        }
    }

    /// `DCM2_numerical_g_node::compute(args)` (0x35ed80): the compute of a numeric node in the walk of
    /// `do_the_compute`. A node with a status that is not 11 gives `true` with no change. O(n + m) and the cost of
    /// [`Self::subdiagram_compute`].
    ///
    /// The node calls `DCM2_subdiagram::compute(normal, propagation, false, true)`. Then:
    ///
    /// - For the results 2 and 3: [`Self::numerical_restore_graph`] (slot 186). With `incremental`, the node gets
    ///   the incremental mark ([`Self::mark_incremental`]) if the solve modified the members (+178), if a fixed record
    ///   (the array +88) has the mark or is dragged (`being_dragged_directly(false)`), or if a member (the array +56)
    ///   is a regenerated parametric (`a_regenerated_parametric(false)`). Before the marks, an e record with an
    ///   equation that is not linear gives `invalidate_incremental`. Measured with `gdb` in the wide model 8979 (the
    ///   first drag): the call at 0x35f095 writes the status 4, and `drag` (0x438850) then marks the full resolved
    ///   list incremental. The result is `true`.
    /// - For the result 1: with `incremental`, `invalidate_incremental`. The byte +2813 of the partition becomes 0, and
    ///   `restore_subgraphs` (slot 187, [`Self::numerical_restore_subgraphs`]) runs. The result is `true`.
    /// - For the result 0: the worst t status 0 and the solve statistic 8 for the apply states 2, 5 to 9, 12, and 13,
    ///   then slot 186. The result is `false`.
    ///
    /// # Panics
    ///
    /// For a conic member (`a_regenerated_parametric`, task B.3), and for the panics of the compute.
    pub fn numerical_g_node_compute(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        args: &crate::compute::ComputeArgs,
    ) -> bool {
        if self.s_status(g) != RESOLVED {
            return true;
        }
        let mut s = *self.g_nodes[g]
            .subdiagram
            .take()
            .expect("a numeric node holds its subdiagram");
        let result = self.subdiagram_compute(
            p,
            &mut s,
            args.normal_pass,
            args.transform_propagation,
            false,
            true,
            None,
        );
        if result == 1 {
            // `invalidate_incremental` (0x659c40) writes 4 into the incremental status (+2816). Slot 187 of the node
            // is `restore_subgraphs`, thus the original calls slot 62 of each v record directly.
            if args.incremental {
                self.partitions[p].incremental_status = 4;
            }
            self.partitions[p].compute_complete = false;
            self.numerical_restore_subgraphs(&s);
            self.g_nodes[g].subdiagram = Some(Box::new(s));
            return true;
        }
        if result == 0 {
            // `**(partition +2400 +256)` is the apply state: `CSWTCH_176` (0xb8cbc0) gives 1 for the states 2, 5, 6,
            // 12, and 13, and the states 7 to 9 also get the worst t status 0 and the solve status 8 of the g2
            // globals of the subdiagram (+16).
            if matches!(self.globals.apply_state.0, 2 | 5..=9 | 12 | 13) {
                self.set_worst_t_status(g, crate::model::status::TStatus::Failed);
                self.subdiagram_statuses(&s)
                    .increment(crate::system::solve_statuses::Stat::JigComputeFails, 1);
            }
            self.numerical_restore_graph(g, &s);
            self.g_nodes[g].subdiagram = Some(Box::new(s));
            return false;
        }
        self.numerical_restore_graph(g, &s);
        if args.incremental {
            // The v records (the array +72) from the first: slot 4 (`an_e_node`) of the v node, then slot 154
            // (`linear_equation`) of slot 69 (`actual_e_node`). The first e node with an equation that is not linear
            // stops the loop with `invalidate_incremental` (0x659c40), which writes 4 into the incremental status
            // (+2816). An inequality is not a linear equation ([`crate::system::e_node::Equation::linear_equation`]):
            // measured with `gdb` in the ineq model 135 (the first drag), the call after the compute of the numeric
            // node of an inequality writes 4, and the incremental compute computes the resolved list again.
            if s.v_array()
                .into_iter()
                .any(|r| matches!(r, VRecord::E(e) if !self.e_nodes[e].equation.linear_equation()))
            {
                self.partitions[p].incremental_status = 4;
            }
            if s.modified {
                self.mark_incremental(g);
            }
            // The fixed records (+80, +88), not the members.
            for r in &s.fixed {
                if self.g_nodes[g].flags & G_INCREMENTAL != 0 {
                    break;
                }
                if self.g_nodes[r.node].flags & G_INCREMENTAL != 0 || self.drag_status(r.node) != 0 {
                    self.mark_incremental(g);
                }
            }
            // The members (+48, +56) again: a regenerated parametric gives the incremental mark, until the node has it.
            // The loop agrees with the decompiled 0x35ed80. Of the 150 CAD models of the baseline c8497674 that
            // stopped here, 16 agree and 5 diverge without the stop, and 113 stop at `failing_constraints` of a spline.
            for r in &s.g {
                if self.g_nodes[g].flags & G_INCREMENTAL != 0 {
                    break;
                }
                if self.a_regenerated_parametric(r.node, false) {
                    self.mark_incremental(g);
                }
            }
        }
        self.g_nodes[g].subdiagram = Some(Box::new(s));
        true
    }

    /// `DCM2_numerical_g_node::restore_graph()` (slot 186, 0x35e180). O(n + m).
    ///
    /// 1. `DCM2_subdiagram::set_status(UNDER_DEF, null)` (0xaaa2d0, [`Self::subdiagram_set_status`]): 13 is not a
    ///    status of `DCM2_not_consistent`. Thus each member gets the status 13 (`set_g_node_status`, 0xaa3540), and
    ///    each v record gets min(13, 11) = 11 (slot 232 of the d node or of the r node).
    ///    `allowed_to_overwrite_status` (slot 120) is the base function. The d nodes have no parameter node
    ///    (`set_p_node_compute_statuses`).
    ///
    /// `set_g_node_status` calls slot 29 (`DCM2_g_node::set_status(13, true)`, 0x930f20), which ignores its bool and
    /// skips only the statuses 4, 5, 14, and 15. Then slot 96 (`set_member_statuses(13, true)`, 0x283430), which has
    /// no body for a member that is not a set. Then slot 29 of the r node of each radius bond (+176): in
    /// `p4_linear_pattern_numeric`, the step r node of the linear pattern gets 13, and then its v record gets 11. A
    /// pattern node does not override the slots 29 and 96 (section 47.11 of the notes), and the pattern star does
    /// not override them ([`crate::system::pattern_star::PATTERN_STAR_G_SLOTS`], measured with `gdb`).
    /// 2. The node gets the status 13 (slot 232, `DCM2_g_node::set_status(13, false)`).
    /// 3. `restore_subgraphs` (slot 187, [`Self::numerical_restore_subgraphs`]). The original calls it directly
    ///    because slot 187 of the node is `DCM2_numerical_g_node::restore_subgraphs`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::subdiagram_set_status`].
    pub fn numerical_restore_graph(&mut self, g: Id<GNode>, s: &Subdiagram) {
        self.subdiagram_set_status(s, UNDER_DEF);
        self.set_g_status(g, UNDER_DEF);
        self.numerical_restore_subgraphs(s);
    }

    /// `DCM2_numerical_g_node::restore_subgraphs()` (slot 187, 0x35cb40). O(m · (h + b)) in the v records, the hes
    /// nodes, and the bonds of the equal sizes.
    ///
    /// Slot 62 (`call [rax+1F0h]` at 0x35cb72) of the v node (+0) of each v record, in the sequence of the array +72.
    /// The loop reads the count +64 again after each record, and slot 62 does not change the subdiagram. Slot 62 of
    /// the vtable of `DCM2_d_node` and of the vtables of its 22 subclasses is [`Self::restore_subgraph`] (0x402820,
    /// read in the relocations of the library). Slot 62 of an r node and of a lock r node is the empty function
    /// 0xb853f0 of `DCM2_v_node`.
    ///
    /// # Panics
    ///
    /// Where [`Self::restore_subgraph`] panics.
    pub fn numerical_restore_subgraphs(&mut self, s: &Subdiagram) {
        for v in &s.v {
            if let VNode::D(d) = v.node {
                self.restore_subgraph(d);
            }
        }
    }

    /// `DCM2_numerical_g_node::erase()` (slot 21, 0x35d040) in `DCM2_g_node::clean_up` (0x5fb440): `system(true)` of
    /// the node is true, thus `clean_up_nodes` erases it. O(1).
    ///
    /// Slot 11 of the subdiagram (the deleting destructor, 0xabdfd0) erases the rows and the other internal lists of
    /// the subdiagram, which the port drops with the box. Then `DCM2_g_node::erase` (0x5fb5b0): the node has no bond
    /// and is internal, thus it sends no `erased_node` and no `erasing`. The node leaves its list, and the erase frees
    /// the bond list, the geometry, and the node. The members keep the node at +304 until their own `clean_up`
    /// writes null.
    ///
    /// Measured: the original erases the node in `clean_up_nodes` of the reset of `merge_all` at the delete of the
    /// system, after one `re_initialise` in the second solve of `n3_angle_lines_numerical`.
    ///
    /// `DCM2_part_od_sub_g_node::erase()` (slot 21, 0x35d060) has the same steps: slot 11 of the subdiagram (+528) if
    /// it is not null, then `DCM2_g_node::erase`. Thus the function also erases a node with [`GNode::part_od`].
    ///
    /// # Panics
    ///
    /// If the node has no subdiagram, or if it has a bond.
    pub(crate) fn erase_numerical_g_node(&mut self, g: Id<GNode>) {
        let node = &self.g_nodes[g];
        assert!(
            node.subdiagram.is_some() || node.part_od.is_some(),
            "DCM2_numerical_g_node::erase (0x35d040) of a node with no subdiagram"
        );
        let list = node.bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a numeric g node with a bond (0x5fb5b0)"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the node is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }

    /// `DCM2_subdiagram::n_constraints_correction()` (0xac3720): the sum of the constraint corrections (+56) of the
    /// v records. O(m) in the v records.
    ///
    /// A record of a d node (slot 3 of the v node, then slot 65) with a row of the status 0 subtracts its correction
    /// again if the d node has the bit 0x4000 of +296, or if its star (slot 279, [`Self::star_of_d`]) is already in
    /// the flagged set (`DCM2_flagged_nodes_base::push` gives `false`). A correction comes from the mark of the mode 3
    /// of `remove_overconstraining_equation` (`mark_occ_vn`, 0x6d29c0).
    ///
    /// # Panics
    ///
    /// For an r node record with a row of the status 0 and a correction that is not 0 (task N.7).
    #[must_use]
    pub fn n_constraints_correction(&self, s: &Subdiagram) -> i32 {
        let mut sum = 0;
        let mut flagged = std::collections::HashSet::new();
        for v in &s.v {
            sum += v.constraint_correction;
            if !v.any_status_equal(0) {
                continue;
            }
            let VNode::D(d) = v.node else {
                assert!(
                    v.constraint_correction == 0,
                    "the correction of an r node row with the status 0 in n_constraints_correction (0xac3720) comes \
                     with task N.7"
                );
                continue;
            };
            let again = self.d_nodes[d].flags & 0x4000 != 0 || self.star_of_d(d).is_some_and(|g| !flagged.insert(g));
            if again {
                sum -= v.constraint_correction;
            }
        }
        sum
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::contains(g, false, true)` (0xaafea0): `true` if `g` or its set (`DCM2_g_node::my_set(false)`,
    /// 0x5f3c90) is a member. `my_set` of a node that is not in a set is null, and no member is null. O(n) in the
    /// members.
    pub(crate) fn contains_member(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        let set = self.my_set(g);
        s.g.iter().any(|r| r.node == g || Some(r.node) == set)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::nodes_of;
    use crate::numeric::params::SubResolvabilityParameters;
    use crate::numeric::subdiagram::tests::free_angle_lines;
    use crate::system::test_app::TestApp;

    #[test]
    fn the_numeric_node_takes_the_members_into_the_plan() {
        let (mut s, [l1, l2, p3, p4], d) = free_angle_lines();
        let main = s.main;
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        let counter = s.partitions[main].plan_counter;
        let node = s.new_numerical_g_node(main, sub);
        let (resolved, unknown) = (s.partitions[main].resolved, s.partitions[main].unknown);
        s.subdiagram_resolve(main, node, resolved, unknown);
        // The node is at the head first, and the members go before it.
        let plan = nodes_of(&s.g_nodes, &s.g_lists, resolved);
        assert_eq!(plan.len(), 3);
        assert_eq!(plan[2], node);
        assert!(plan.contains(&l2) && plan.contains(&p3));
        assert_eq!(s.g_nodes[node].sequence, counter);
        assert_eq!(s.partitions[main].plan_counter, counter + 1);
        assert!(s.geometry(node).is_not_geometry());
        for g in [node, l2, p3] {
            assert_eq!(s.s_status(g), RESOLVED);
        }
        for g in [l2, p3] {
            assert_eq!(s.g_nodes[g].computing_object, Some(node));
            assert_eq!(s.g_nodes[g].root_number, -1);
            assert_eq!(s.geometry(g).flags_372 & 1, 0, "set_undo_for_dynamic (0x5b0440)");
        }
        for &x in &d {
            assert_eq!(s.d_nodes[x].flags & D_NUMERICALLY_RESOLVED, D_NUMERICALLY_RESOLVED);
        }
        // The bonds of the fixed neighbours become passive, and the bonds of the members stay active.
        for g in [l1, p4] {
            let list = s.g_nodes[g].bonds;
            assert!(
                nodes_of(&s.bonds, &s.bond_lists, list)
                    .iter()
                    .all(|&h| s.bonds[h].passive)
            );
        }
        let list = s.g_nodes[p3].bonds;
        assert!(
            nodes_of(&s.bonds, &s.bond_lists, list)
                .iter()
                .all(|&h| !s.bonds[h].passive)
        );
        let sub = s.g_nodes[node].subdiagram.as_ref().expect("the subdiagram");
        assert!(sub.rows.is_empty());
        assert!(!sub.minimum, "no d record is a minimum");
        assert_eq!(s.n_constraints_correction(sub), 0);
        // A node with a different status has no compute.
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        s.set_g_status(node, 13);
        assert!(s.numerical_g_node_compute(main, node, &args));
        // The compute of the node: the members, the d nodes, and the node get the statuses of `restore_graph`.
        s.set_g_status(node, RESOLVED);
        assert!(s.numerical_g_node_compute(main, node, &args));
        for g in [node, l2, p3] {
            assert_eq!(s.s_status(g), UNDER_DEF);
        }
        for &x in &d {
            assert_eq!(s.d_nodes[x].s_status[0], RESOLVED);
        }
        assert!(s.g_nodes[node].subdiagram.is_some());
        assert_eq!(s.g_nodes[node].flags & G_INCREMENTAL, 0);
        // `DCM2_numerical_g_node::re_initialise` (0x35d700) clears the byte +370 of the subdiagram.
        if let Some(sub) = s.g_nodes[node].subdiagram.as_mut() {
            sub.flag_370 = true;
        }
        s.re_initialise(node);
        assert!(!s.g_nodes[node].subdiagram.as_ref().is_some_and(|sub| sub.flag_370));
    }

    /// The model of [`free_angle_lines`] after `subdiagram_resolvable` of the line 2, with a DISTANCE d5 between the
    /// fixed point 4 and the fixed line 1. d5 is a renormalised d node in a ring with `partner` (d5 itself, or the
    /// DISTANCE between the point 4 and the free point 3), and the subdiagram has d5 in its list +96. The result is
    /// the system, the subdiagram, d5, and the DISTANCE of the points 4 and 3.
    fn renormalised_in_the_list(to_point_3: bool) -> (System<TestApp>, Subdiagram, Id<DNode>, Id<DNode>) {
        let (mut s, [l1, l2, _, p4], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        s.app.dimensions.insert(15, (dcm_types::enums::DType::Distance, 4.0));
        let d5 = s.add_d(AppPtr::from_addr(15), p4, l1).expect("a dimension");
        let ring = |partner| crate::system::split_off::Renormalised {
            partner,
            marker: None,
            active: true,
        };
        let partner = if to_point_3 { d[3] } else { d5 };
        s.split_nodes.renormalised.insert(d5, ring(partner));
        if to_point_3 {
            s.split_nodes.renormalised.insert(d[3], ring(d5));
        }
        sub.renormalised.push(d5);
        (s, sub, d5, d[3])
    }

    #[test]
    fn the_test_of_a_renormalised_d_node_reads_the_ends_of_its_partner() {
        let (mut s, mut sub, d5, d4) = renormalised_in_the_list(true);
        // The partner of d5 has the free point 3, and the partner of d4 (d5) has two fixed ends.
        assert!(!s.renormalised_partner_fixed(&sub, d5));
        assert!(s.renormalised_partner_fixed(&sub, d4));
        sub.single = true;
        assert!(!s.renormalised_partner_fixed(&sub, d4));
        // A ring of one: the partner is the d node itself.
        let ring = crate::system::split_off::Renormalised {
            partner: d5,
            marker: None,
            active: true,
        };
        s.split_nodes.renormalised.insert(d5, ring);
        sub.single = false;
        assert!(s.renormalised_partner_fixed(&sub, d5));
    }

    #[test]
    fn a_renormalised_d_node_with_fixed_ends_of_its_partner_gets_the_numerical_resolve() {
        let (mut s, sub, d5, _) = renormalised_in_the_list(false);
        let main = s.main;
        let node = s.new_numerical_g_node(main, sub);
        let (resolved, unknown) = (s.partitions[main].resolved, s.partitions[main].unknown);
        s.subdiagram_resolve(main, node, resolved, unknown);
        assert_eq!(s.d_nodes[d5].s_status[0], RESOLVED);
        assert_eq!(s.d_nodes[d5].flags & D_NUMERICALLY_RESOLVED, D_NUMERICALLY_RESOLVED);
        // `free_subgraph` (0x3fe470) clears the byte +320, and the two ends are not members: the bonds are passive.
        assert!(!s.split_nodes.renormalised[&d5].active);
        assert!(s.d_nodes[d5].bonds.iter().all(|&h| s.bonds[h].passive));
    }

    #[test]
    fn a_renormalised_d_node_with_a_free_end_of_its_partner_gets_only_the_status() {
        let (mut s, sub, d5, _) = renormalised_in_the_list(true);
        let main = s.main;
        let node = s.new_numerical_g_node(main, sub);
        let (resolved, unknown) = (s.partitions[main].resolved, s.partitions[main].unknown);
        s.subdiagram_resolve(main, node, resolved, unknown);
        assert_eq!(s.d_nodes[d5].s_status[0], RESOLVED);
        assert_eq!(s.d_nodes[d5].flags & D_NUMERICALLY_RESOLVED, 0);
        assert!(s.split_nodes.renormalised[&d5].active);
        assert!(s.d_nodes[d5].bonds.iter().all(|&h| s.bonds[h].passive));
    }

    #[test]
    fn the_resolve_of_a_minimum_d_record_sets_the_minimum() {
        let (mut s, [_, l2, ..], d) = free_angle_lines();
        let main = s.main;
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        assert!(!sub.minimum);
        let record = sub.v[0].d_node("the test");
        let node = s.new_numerical_g_node(main, sub);
        s.minimum_d_nodes.insert(record);
        assert!(d.contains(&record));
        let (resolved, unknown) = (s.partitions[main].resolved, s.partitions[main].unknown);
        s.subdiagram_resolve(main, node, resolved, unknown);
        let sub = s.g_nodes[node].subdiagram.as_ref().expect("the subdiagram");
        assert!(
            sub.minimum,
            "set_minimize (0xaa92d0) of DCM2_subdiagram::resolve (0x75ea10)"
        );
    }

    #[test]
    fn the_restore_of_a_numeric_node_gives_slot_62_to_each_d_record() {
        use super::super::subdiagram::NumericV;
        let passive =
            |s: &System<crate::system::test_app::TestApp>, d: Id<DNode>| s.d_nodes[d].bonds.map(|h| s.bonds[h].passive);
        // The hes list of the equal size is [second, first], and the first internal distance is the defining one.
        let (mut s, _, internal) = crate::system::equal_size::tests::resolved();
        let seed = s.bonds[s.d_nodes[internal[1]].bonds[0]].g_node;
        let mut sub = Subdiagram::new(seed, false);
        sub.v.push(NumericV::new(VNode::D(internal[0])));
        s.numerical_restore_subgraphs(&sub);
        assert_eq!(
            passive(&s, internal[0]),
            [true, true],
            "the defining hes node is not before itself"
        );
        // The record of the hes node before the defining one activates the two bonds of the defining one.
        sub.v.push(NumericV::new(VNode::D(internal[1])));
        let node = s.d_nodes[internal[1]].bonds.map(|h| s.bonds[h].g_node)[1];
        s.numerical_restore_graph(node, &sub);
        assert_eq!(passive(&s, internal[0]), [false, false]);
        assert_eq!(s.s_status(node), UNDER_DEF);
    }

    #[test]
    fn clean_up_erases_the_numeric_node_with_no_callback() {
        let (mut s, [_, l2, p3, _], _) = free_angle_lines();
        let main = s.main;
        let mut sub = Subdiagram::new(l2, false);
        let mut params = SubResolvabilityParameters::global(true, false, false);
        assert_eq!(s.subdiagram_resolvable(&mut sub, &mut params, true, None), 1);
        let node = s.new_numerical_g_node(main, sub);
        let (resolved, unknown) = (s.partitions[main].resolved, s.partitions[main].unknown);
        s.subdiagram_resolve(main, node, resolved, unknown);
        // Slot 55 (`DCM2_part_od_sub_g_node::system`, 0x35c7b0) gives 1.
        assert!(s.system_node(node));
        let geometries = s.geometries.len();
        s.app.take_log();
        s.partitions[main].e_status = 1;
        s.reset(main, false);
        assert!(!s.g_nodes.contains(node));
        assert_eq!(s.geometries.len(), geometries - 1);
        assert!(s.app.take_log().is_empty());
        for g in [l2, p3] {
            assert_eq!(s.g_nodes[g].computing_object, None);
        }
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown).len(), 4);
    }
}
