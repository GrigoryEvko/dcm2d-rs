//! The manager functions of the slots of the evaluate script between `set_starting_positions` and the internal
//! evaluate: 69 (`ensure_dcm_internal_bonds`), 67 (`reset_geometry_transforms`), 68 (`reset_output_statuses`), 89
//! (`activate_lock_bonds`), 112 (`dynamically_update_roots`), 114 (`set_all_bond_roots`), and 109
//! (`store_temporary_node_statuses`), and the slots 110 (`restore_temporary_node_statuses`) and 85
//! (`regenerate_parametrics_and_splines`) after the internal evaluate. After slot 110, the script calls 73
//! (`are_external_constraints_satisfied`), 74 (`check_constraints_satisfied`), 75 thru 79 (the caches, partly in
//! the module `positions`), 58 (`fix_inverted_roots`), 59 (`output_inversions`), and 81 (`set_statuses`).
//!
//! The slots 69, 67, 68, and 85 run in the scope of a `DCM2_internal_evaluate_manager(globals, true)` (0x553080): the
//! manager globals byte +33 is set during the call if the geometry positions cache exists
//! ([`super::Pgm::in_pgm_internal_evaluate`]).

use dcm_frustum::app::Application;

use super::{InfoEntry, InfoNode, NodeInfo, not_ported};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::edit::status_slot;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::recompute_equal_size_values()` (0x81a530) of slot 197 (0x813490): the result is `false`
    /// for an empty resolved list (+72) of the main partition, else `true`. O(n) in the nodes of the list, plus the
    /// computes.
    ///
    /// Each node of the list, from the head (the plain list walk, not the walk into the members of a set), that is
    /// an equal size (slot 266, `equal_size`) gets slot 367 of the equal size (`compute_size`): the size takes the
    /// value of its d nodes in the present state. The results of slot 367 are not read. A `DCM2_external_equal_dist`
    /// has no slot 367 of its own.
    ///
    /// # Panics
    ///
    /// For the panics of the `compute_size` functions.
    pub fn pgm_recompute_equal_size_values(&mut self) -> bool {
        use crate::system::equal_distance::EqualSizeKind;
        let resolved = self.partitions[self.main].resolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, resolved);
        if nodes.is_empty() {
            return false;
        }
        for g in nodes {
            if self.g_nodes[g].equal_size.is_none() {
                continue;
            }
            match self.equal_size(g).kind {
                // `DCM2_external_equal_dist` does not have its own slot 367: it is `DCM2_equal_dist::compute_size`.
                EqualSizeKind::Dist | EqualSizeKind::External => self.equal_dist_compute_size(g),
                EqualSizeKind::Dir => self.equal_dir_compute_size(g),
                EqualSizeKind::Cur => self.equal_cur_compute_size(g),
                EqualSizeKind::CurD => self.equal_cur_d_compute_size(g),
                EqualSizeKind::Para => self.equal_para_compute_size(g),
                EqualSizeKind::First | EqualSizeKind::Second => self.equal_der_compute_size(g),
            };
        }
        true
    }

    /// Run `work` in the scope of `DCM2_internal_evaluate_manager(globals, true)` (0x553080, the destructor 0x5530b0).
    pub(super) fn in_internal_evaluate_manager<T>(&mut self, work: impl FnOnce(&mut Self) -> T) -> T {
        let saved = self.pgm.in_pgm_internal_evaluate;
        self.pgm.in_pgm_internal_evaluate = self.pgm.positions.is_some();
        let result = work(self);
        self.pgm.in_pgm_internal_evaluate = saved;
        result
    }

    /// `DCM2_idim_sys_manager::ensure_dcm_internal_bonds()` (0x819fa0, slot 69): on each partition of the list,
    /// `process_equal_distance_constraints(list, true)` (0x4624a0) on the dimension list (+104) and on the
    /// auto-dimension list (+2912), then `process_pgm_loop_dimensions` (0x82b960). The result is `true`. O(n) in the
    /// d nodes.
    ///
    /// With `true`, the walk does not pass the d nodes with a passive first bond, and it passes an EQUAL_DISTANCE
    /// whose equal size (+344) exists. A list with no EQUAL_DISTANCE and no external equal d node does not change.
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE and an external equal d node (slot 89 of the d node and the stacks of the walk), and for
    /// the loop d nodes (refer to `process_pgm_loop_dimensions`).
    pub(crate) fn ensure_dcm_internal_bonds(&mut self) -> bool {
        self.in_internal_evaluate_manager(|s| {
            for p in s.partition_list.clone() {
                let lists = [s.partitions[p].dimensions, s.partitions[p].auto_dimensions];
                let equal = lists
                    .into_iter()
                    .flat_map(|list| nodes_of(&s.d_nodes, &s.d_lists, list))
                    .any(|d| s.d_nodes[d].kind == ConstraintKind::EQUAL_DISTANCE || s.is_external_equal_d(d));
                if equal {
                    not_ported(
                        "process_equal_distance_constraints(list, true) of an equal distance in \
                         ensure_dcm_internal_bonds",
                        0x46_24a0,
                    );
                }
                if p == s.main {
                    s.process_pgm_loop_dimensions();
                }
            }
            true
        })
    }

    /// `DCM2_idim_sys_manager::reset_geometry_transforms()` (0x819ee0, slot 67): on each partition of the list,
    /// `DCM2_idimension_system::initialise_for_resolve(false)` (0x6382d0: the resolved, the unknown, and the
    /// unresolved list, and the help point transforms of the dimension and the system dimension list), then
    /// `splines_and_conics_previous_eq_current(false, true)` and `splines_and_conics_inter_eq_current(false)`. The
    /// result is `true`. O(n) in the nodes.
    pub(crate) fn reset_geometry_transforms(&mut self) -> bool {
        self.in_internal_evaluate_manager(|s| {
            for p in s.partition_list.clone() {
                s.use_g2(p);
                let partition = &s.partitions[p];
                let lists = [partition.resolved, partition.unknown, partition.unresolved];
                for list in lists {
                    s.initialise_for_resolve(list, false);
                }
                s.initialise_help_point_transforms(p);
                s.splines_and_conics_previous_eq_current(p);
                s.drag_splines_inter_eq_current(p);
            }
            true
        })
    }

    /// `DCM2_idim_sys_manager::reset_output_statuses()` (0x819f50, slot 68): `DCM2_idimension_system::
    /// reset_output_statuses` (0x638320) of each partition of the list writes 0 into the public status of the g nodes
    /// of the resolved, the unknown, and the unresolved list (+496), of the d nodes of the dimension and the system dimension
    /// list, of the r nodes of the radius, the auto-dimension, and the system radius list, and of the e nodes of the
    /// two e node lists (+216). The result is `true`. O(n) in the nodes.
    ///
    /// The g lists use `DCM2_g_node_list::apply` (0x72d160), whose `DCM2_g_node_iter` walks the member list of a set
    /// after the set ([`Self::g_list_tree`]). Measured in the `pgm` seed 2636: the member spline of a set keeps no
    /// status 10 after the call, and the `tidy_up` (slot 96) after it sends no `g_status` for it.
    pub(crate) fn reset_output_statuses(&mut self) -> bool {
        self.in_internal_evaluate_manager(|s| {
            for p in s.partition_list.clone() {
                let partition = &s.partitions[p];
                let g_lists = [partition.resolved, partition.unknown, partition.unresolved];
                let d_lists = [partition.dimensions, partition.system_dimensions];
                let r_lists = [partition.radii, partition.auto_radii, partition.system_radii];
                let e_lists = [partition.equations, partition.system_equations];
                for g in g_lists
                    .into_iter()
                    .flat_map(|list| s.g_list_tree(list))
                    .collect::<Vec<_>>()
                {
                    s.g_nodes[g].status = 0;
                }
                for d in d_lists
                    .into_iter()
                    .flat_map(|list| nodes_of(&s.d_nodes, &s.d_lists, list))
                    .collect::<Vec<_>>()
                {
                    s.d_nodes[d].status = 0;
                }
                for r in r_lists
                    .into_iter()
                    .flatten()
                    .flat_map(|list| nodes_of(&s.r_nodes, &s.r_lists, list))
                    .collect::<Vec<_>>()
                {
                    s.r_nodes[r].status = 0;
                }
                for e in e_lists
                    .into_iter()
                    .flatten()
                    .flat_map(|list| nodes_of(&s.e_nodes, &s.e_lists, list))
                    .collect::<Vec<_>>()
                {
                    s.e_nodes[e].status = 0;
                }
            }
            true
        })
    }

    /// `DCM2_idim_sys_manager::activate_lock_bonds()` (0x819320) of slot 89 (`activate_lock_bonds`, 0x810e10): on
    /// each partition, from the tail of the partition list to the head, `DCM2_idimension_system::activate_lock_bonds`
    /// (0x635ff0), which is `DCM2_r_node_list::activate_and_do_lock_constraints` (0x942540) on the radius list: slot
    /// 52 (`activate(true)`) of each r node that is not a lock, from the head, then of the locks (refer to
    /// `r_node_initialise_sequence`). The result is `true`. O(n) in the r nodes.
    pub(crate) fn activate_lock_bonds(&mut self) -> bool {
        for p in self.partition_list.clone().into_iter().rev() {
            let Some(radii) = self.partitions[p].radii else {
                continue;
            };
            let nodes: Vec<_> = nodes_of(&self.r_nodes, &self.r_lists, radii)
                .into_iter()
                .map(|r| (r, self.r_nodes[r].lock.map(|_| self.r_nodes[r].kind)))
                .collect();
            for r in crate::system::locks::r_node_initialise_sequence(&nodes) {
                if self.r_nodes[r].lock.is_some() {
                    self.activate_lock_r_node(r);
                } else {
                    self.activate_r_node(r);
                }
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::regenerate_parametrics_splines_and_conics(2, false)` (0x8192b0, slot 85): on each
    /// partition of the ring from the second (`regenerate_some_parametrics(2)`, 0x635f70, and
    /// `regenerate_all_splines_and_conics(false, false)`). The result is `true` if each regenerate succeeds. O(n) in
    /// the nodes.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric (`DCM2_g_node_list::regenerate_parametrics`), and for the stops of
    /// `regenerate_all_splines_and_conics`.
    pub(crate) fn regenerate_parametrics_and_splines(&mut self) -> bool {
        self.in_internal_evaluate_manager(|s| s.regenerate_ring(false))
    }

    /// The walk of `regenerate_parametrics_splines_and_conics(2, a2)` (0x8192b0) and of the end of
    /// `set_starting_positions` (0x824a60): `regenerate_some_parametrics(2)` and `regenerate_all_splines_and_conics(false,
    /// a2)` on each partition, from the second partition of the ring. O(n) in the nodes.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric (the global data +20), and for the stops of `regenerate_all_splines_and_conics`.
    pub(crate) fn regenerate_ring(&mut self, a2: bool) -> bool {
        let partitions = self.partition_list.clone();
        let Some((&first, rest)) = partitions.split_first() else {
            return true;
        };
        let mut ok = true;
        for p in rest.iter().copied().chain(core::iter::once(first)) {
            self.use_g2(p);
            if self.partitions[p].global_data.parametrics != 0 {
                not_ported(
                    "regenerate_some_parametrics with a parametric (DCM2_g_node_list::regenerate_parametrics)",
                    0x63_5f70,
                );
            }
            ok &= self.regenerate_all_splines_and_conics(p, false, a2);
        }
        ok
    }

    /// `DCM2_idim_sys_manager::set_d_root_numbers(2)` (0x81e100) of slot 114 (`set_all_bond_roots`, 0x811640). The
    /// result is `true`. O(n) in the d nodes, plus the root measures.
    ///
    /// On each partition of the list, with its g2 globals: each d node of the dimension list (+104), of the list +136
    /// (null in the port), and of the system dimension list (+144), from the head, that has dimension data (slot 40,
    /// each d node of the port). With the type 2, `is_pgm_d_node` (0x8156e0) does not change the walk, and it has no
    /// effect. Then the steps of [`Self::set_d_root_number_step`] on each node.
    pub(crate) fn set_all_bond_roots(&mut self) -> bool {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
            for list in lists {
                for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                    self.set_d_root_number_step(p, d);
                }
            }
        }
        true
    }

    /// The steps of `set_d_root_numbers` (0x81e100) and `set_d_root_number` (0x81d950) on one d node `d` of the
    /// partition `p`: with the common line of `special_case_pp_on_l_row_d_node` (0x81d730),
    /// `set_root_number_for_pp_on_l_row_d_node` (0x81daf0), else slot 60 (`set_root_number(1)`). Then, with no bit 0x40
    /// (`ALIGNMENT_SPECIFIED`) in the flag word of the data, `set_circle_root`. O(n) in the resolved g nodes and the v
    /// records of their subdiagrams, plus the root measures.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::special_case_pp_on_l_row_d_node`].
    pub(super) fn set_d_root_number_step(&mut self, p: Id<Partition>, d: Id<crate::system::nodes::DNode>) {
        match self.special_case_pp_on_l_row_d_node(p, d) {
            Some(line) => self.set_root_number_for_pp_on_l_row_d_node(d, line),
            None => self.set_root_number_ref(d, 1),
        }
        if self.d_nodes[d].data.flags & flags::ALIGNMENT_SPECIFIED == 0 {
            self.set_circle_root(d);
        }
    }

    /// `DCM2_idimension_system::special_case_pp_on_l_row_d_node(d)` (0x81d730): for a DISTANCE between two points,
    /// the first g node of the resolved list (+72), from the head, that is numerical (slot 124) and whose subdiagram
    /// contains `d` (`DCM2_subdiagram::contains`, 0xab0370) and the two points (`contains(g, true, true)`, 0xaafea0).
    /// The result is the common line (+80) of the v record of `d` in that subdiagram, or `None`. O(n) in the resolved
    /// g nodes and their records.
    ///
    /// # Panics
    ///
    /// If the subdiagram has no v record of `d` itself (only of an internal d node of an equal derivative): the
    /// original calls `BUG()`.
    fn special_case_pp_on_l_row_d_node(
        &self,
        p: Id<Partition>,
        d: Id<crate::system::nodes::DNode>,
    ) -> Option<Id<GNode>> {
        use crate::system::equal_distance::EqualLink;
        use crate::system::nodes::VNode;
        if self.d_nodes[d].kind != ConstraintKind::DISTANCE {
            return None;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if self.geometry(g1).kind != GeometryKind::POINT || self.geometry(g2).kind != GeometryKind::POINT {
            return None;
        }
        let contains_d = |s: &crate::numeric::subdiagram::Subdiagram| {
            s.v.iter().any(|v| match v.node {
                VNode::D(x) if x == d => true,
                VNode::D(x) => {
                    matches!(self.d_nodes[x].equal, Some(EqualLink::Derivative { origin, .. }) if origin == d)
                }
                VNode::R(_) => false,
            })
        };
        let contains_g =
            |s: &crate::numeric::subdiagram::Subdiagram, g: Id<GNode>| s.g.iter().chain(&s.fixed).any(|r| r.node == g);
        let subdiagram = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved)
            .into_iter()
            .filter_map(|g| self.g_nodes[g].subdiagram.as_deref())
            .find(|s| contains_d(s) && contains_g(s, g1) && contains_g(s, g2))?;
        let Some(record) = subdiagram.v.iter().find(|v| v.node == VNode::D(d)) else {
            not_ported(
                "special_case_pp_on_l_row_d_node with no v record of the d node (BUG() in the original)",
                0x81_d730,
            );
        };
        record.common_line
    }

    /// `DCM2_idimension_system::set_root_number_for_pp_on_l_row_d_node(d, line)` (0x81daf0) of a DISTANCE between two
    /// points: `DCM2_r_p_pl(g1, g2, line, data)` (0xb23bc0), then `set_root(root(1), g2 +138, 0)`. O(1).
    fn set_root_number_for_pp_on_l_row_d_node(&mut self, d: Id<crate::system::nodes::DNode>, line: Id<GNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        self.r_p_pl(d, g1, g2, line);
        let root = self.d_nodes[d].data.root(1);
        let root_writes = self.globals.root_writes;
        self.d_nodes[d].data.set_root(root, root_writes, 0);
    }

    /// `DCM2_idim_sys_manager::set_d_root_number(d, all)` (0x81d950) of slot 113 (`set_bond_root`, 0x8115e0). The
    /// result is `true`, thus the status of the slot is 0. O(b) in the bonds of the g nodes, plus the root measures.
    ///
    /// The steps on the d node `d` in the g2 globals of its partition are the steps of one d node of slot 114
    /// (`set_all_bond_roots`, `set_d_root_number_step`). With `all`, each
    /// of these g nodes with a root number other than −1 gets `DCM2_g_node::calculate_roots(null, 4, 0, false)`
    /// (0x902f60, the state 0 of its `DCM2_apply_transforms`): the g node of the first bond (+120), the g node of the
    /// second bond, and the node of slot 281 (`star_third_node`), or of slot 287 (`symmetry_axis`) if slot 281 gives
    /// null. The view model mode 4 of `find_root_number` (0x907f40) goes to `DCM2_temp_view_model_mode` with the
    /// reference 1, which keeps the state.
    ///
    /// # Panics
    ///
    /// For a DISTANCE between two points with a numerical g node and no common line (`set_d_root_number_step`), and
    /// for the panics of the root measures.
    pub fn pgm_set_bond_root(&mut self, d: Id<crate::system::nodes::DNode>, all: bool) -> bool {
        let p = self.partition_of_d(d);
        self.use_g2(p);
        self.set_d_root_number_step(p, d);
        let [h1, h2] = self.d_nodes[d].bonds;
        if !all {
            return true;
        }
        let third = self.symmetry_axis(d);
        let nodes = [Some(self.bonds[h1].g_node), Some(self.bonds[h2].g_node), third];
        for g in nodes.into_iter().flatten() {
            if self.g_nodes[g].root_number == -1 {
                continue;
            }
            let saved = self.globals.apply_state;
            self.globals.apply_state = crate::model::view::ApplyState(0);
            let _ = self.calculate_roots(g, 0);
            self.globals.apply_state = saved;
        }
        true
    }

    /// `DCM2_idim_sys_manager::store_temporary_node_statuses()` (0x8183b0) of slot 109
    /// (`store_temporary_node_statuses`, 0x811480). The result is `true`. O(n) in the nodes.
    ///
    /// The old temporary nodes info cache (manager +2472) goes, and its destructor clears the temporary cache pointer
    /// of each node in it. The new cache (its byte +0 is 1) gets one entry for each node of the lists of each partition,
    /// from the head of the partition list (`cache_node_statuses`, 0x815280): the unknown, the level-1, the resolved,
    /// and the unresolved list, the dimension list, the system dimension list, the system radius list, the radius list,
    /// the equation list, and the high-level PGM list. The lists +136, +176, and +200 of the original have no node in
    /// the port. `DCM2_s_node_list::cache_node_info` (0x9d70c0) walks each list from the head: the member list of a
    /// set and the p node list of a g node go before the node. `DCM2_nodes_info_cache::cache_node_info` (0x7243e0)
    /// gives each node one entry, which keeps its internal status (`DCM2_s_node::status` in the apply state of the g2
    /// globals of its partition) and its public status ([`NodeInfo`]).
    pub(crate) fn store_temporary_node_statuses(&mut self) -> bool {
        let mut cache = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for p in self.partition_list.clone() {
            let k = status_slot(self.partition_g2(p).apply_state.0);
            for node in self.cache_node_walk(p, &mut seen) {
                cache.push(match node {
                    InfoNode::G(g) => {
                        let node = &self.g_nodes[g];
                        NodeInfo::G {
                            g,
                            status: node.s_status[k],
                            public: node.status,
                            underdefined: node.underdefined,
                        }
                    }
                    InfoNode::D(d) => {
                        let node = &self.d_nodes[d];
                        NodeInfo::D {
                            d,
                            status: node.s_status[k],
                            public: node.status,
                        }
                    }
                    InfoNode::R(r) => {
                        let node = &self.r_nodes[r];
                        NodeInfo::R {
                            r,
                            status: node.s_status[k],
                            public: node.status,
                        }
                    }
                    InfoNode::E(e) => {
                        let node = &self.e_nodes[e];
                        NodeInfo::E {
                            e,
                            status: node.s_status[k],
                            public: node.status,
                        }
                    }
                    InfoNode::P(q) => {
                        let node = &self.p_nodes.nodes[q];
                        NodeInfo::P {
                            p: q,
                            status: node.s_status[k],
                            public: node.status,
                        }
                    }
                    InfoNode::HighLevel(h) => {
                        let node = &self.pgm.nodes[h];
                        NodeInfo::HighLevel {
                            h,
                            status: node.s_status[k],
                            public: node.status,
                        }
                    }
                });
            }
        }
        self.pgm.temporary_cache = Some(cache);
        true
    }

    /// The nodes of `DCM2_idimension_system::cache_node_statuses(cache)` (0x815280) of the partition `p`, in the
    /// sequence of their entries. O(n) in the nodes of the partition.
    ///
    /// `DCM2_s_node_list::cache_node_info` (0x9d70c0) walks each list from the head: the unknown, the level-1, the
    /// resolved, and the unresolved list, the dimension list, the system dimension list, the system radius list, the
    /// radius list, the equation list, and the high-level PGM list of the main partition. The lists +136, +176, and
    /// +200 of the original have no node in the port. The member list of a set (slot 26) and the p node list of a g
    /// node (slot 27) go before the node. A g node that has an entry (`seen`, the cache pointer of the s node) gets no
    /// second one.
    fn cache_node_walk(&self, p: Id<Partition>, seen: &mut std::collections::HashSet<Id<GNode>>) -> Vec<InfoNode> {
        let mut out = Vec::new();
        let q = &self.partitions[p];
        let g_lists = [
            Some(q.unknown),
            q.plan.level_1_list,
            Some(q.resolved),
            Some(q.unresolved),
        ];
        for list in g_lists.into_iter().flatten() {
            self.cache_g_list_walk(list, seen, &mut out);
        }
        for list in [q.dimensions, q.system_dimensions] {
            out.extend(
                nodes_of(&self.d_nodes, &self.d_lists, list)
                    .into_iter()
                    .map(InfoNode::D),
            );
        }
        for list in [q.system_radii, q.radii].into_iter().flatten() {
            out.extend(
                nodes_of(&self.r_nodes, &self.r_lists, list)
                    .into_iter()
                    .map(InfoNode::R),
            );
        }
        if let Some(list) = q.equations {
            out.extend(
                nodes_of(&self.e_nodes, &self.e_lists, list)
                    .into_iter()
                    .map(InfoNode::E),
            );
        }
        if p == self.main {
            out.extend(self.pgm.order.iter().copied().map(InfoNode::HighLevel));
        }
        out
    }

    /// The g node part of `DCM2_s_node_list::cache_node_info` (0x9d70c0) on the list `list`. O(n).
    fn cache_g_list_walk(
        &self,
        list: Id<crate::model::list::NodeList<GNode>>,
        seen: &mut std::collections::HashSet<Id<GNode>>,
        out: &mut Vec<InfoNode>,
    ) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(data) = &self.g_nodes[g].app_set {
                self.cache_g_list_walk(data.members, seen, out);
            }
            if let Some(&plist) = self.p_nodes.by_g.get(&g) {
                out.extend(
                    nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, plist)
                        .into_iter()
                        .map(InfoNode::P),
                );
            }
            if seen.insert(g) {
                out.push(InfoNode::G(g));
            }
        }
    }

    /// The entries of the nodes info cache (manager +2464) of the partition `p`: `cache_node_statuses` (0x815280) in
    /// `DCM2_idimension_system::cache_geometry_positions` (0x821400). O(n) in the nodes of the partition.
    ///
    /// Each entry gets the internal status of the node in the apply state of the g2 globals of `p` (+24) and the first
    /// stored internal status (+28, the s node +84). A g node entry (0x724100) gets its public status (+496), its
    /// second previous status (+504), its under-defined bit set (+508), and its second previous bit set (+516). A v
    /// node entry (0x7241f0) gets the public status (+216) and the second previous status (+224). A p node entry
    /// (0x7242c0) gets the public status (+256) and the first previous status (+252).
    pub(crate) fn cache_node_statuses(
        &self,
        p: Id<Partition>,
        seen: &mut std::collections::HashSet<Id<GNode>>,
        cache: &mut Vec<InfoEntry>,
    ) {
        let k = status_slot(self.partition_g2(p).apply_state.0);
        for node in self.cache_node_walk(p, seen) {
            let (status, stored, words) = match node {
                InfoNode::G(g) => {
                    let n = &self.g_nodes[g];
                    let words = [
                        n.status,
                        n.previous_status[1],
                        n.underdefined,
                        n.previous_underdefined[1],
                    ];
                    (n.s_status[k], n.stored_status[0], words)
                }
                InfoNode::D(d) => {
                    let n = &self.d_nodes[d];
                    (
                        n.s_status[k],
                        n.stored_status[0],
                        [n.status, n.previous_status[1], 0, 0],
                    )
                }
                InfoNode::R(r) => {
                    let n = &self.r_nodes[r];
                    (
                        n.s_status[k],
                        n.stored_status[0],
                        [n.status, n.previous_status[1], 0, 0],
                    )
                }
                InfoNode::E(e) => {
                    let n = &self.e_nodes[e];
                    (
                        n.s_status[k],
                        n.stored_status[0],
                        [n.status, n.previous_status[1], 0, 0],
                    )
                }
                InfoNode::P(q) => {
                    let n = &self.p_nodes.nodes[q];
                    (
                        n.s_status[k],
                        n.stored_status[0],
                        [n.status, n.previous_status[0], 0, 0],
                    )
                }
                InfoNode::HighLevel(h) => {
                    let n = &self.pgm.nodes[h];
                    (
                        n.s_status[k],
                        n.stored_status[0],
                        [n.status, n.previous_status[1], 0, 0],
                    )
                }
            };
            cache.push(InfoEntry {
                node,
                status,
                stored,
                words,
            });
        }
    }

    /// The cache part of `DCM2_s_node::set_statuses_from_current(true)` (0x9d6ae0) for the nodes `walked` of
    /// `end_of_resolve`, each with its status in the apply state. O(n + w) in the entries and the walked nodes.
    ///
    /// The constructor of an entry of the nodes info cache (0x723f00, `set_cache_pointer` 0x9d6ef0) keeps the entry in
    /// the status record of its node (+104). With the argument `true`, if the internal status of the entry (+24) and
    /// its stored status (+28) are each 16 or 1, the two get the status of the node in the apply state. Thus slot 77
    /// (`update_node_undo_statuses_from_internal_cache`) writes the statuses of the resolve into the stored statuses
    /// of a node that was new or not consistent at the time of slot 51. Measured with `gdb` in the `pgm` seed 45: the
    /// point of app#12 gets +84 = +88 = 11 from `end_of_resolve` in the internal evaluate of slot 70, and slot 77
    /// writes 11 again from its entry. Thus `internal_undo(DCM_UNDO_TO_PREVIOUS)` gives back 11, and slot 142 gives
    /// 10.
    pub(crate) fn update_info_entries_from_current(&mut self, walked: &[(InfoNode, i32)]) {
        let Some(cache) = self.pgm.info_cache.as_mut() else {
            return;
        };
        if walked.is_empty() {
            return;
        }
        // The first entry of each node: `set_cache_pointer` keeps only one entry in the record of a node.
        let mut index = std::collections::HashMap::with_capacity(cache.len());
        for (i, entry) in cache.iter().enumerate() {
            index.entry(entry.node).or_insert(i);
        }
        for &(node, status) in walked {
            let Some(&i) = index.get(&node) else { continue };
            let entry = &mut cache[i];
            if matches!(entry.stored, 16 | 1) && matches!(entry.status, 16 | 1) {
                entry.status = status;
                entry.stored = status;
            }
        }
    }

    /// `DCM2_idim_sys_manager::toggle_status_caches()` (0x818580) of slot 76 (0x8109f0): with a nodes info cache
    /// (+2464), `toggle_status` of each entry with a node (`DCM2_nodes_info_cache::toggle_status_caches`, 0x7239b0).
    /// The result is `true`. O(n) in the entries.
    ///
    /// A g node entry (0x7239f0) writes the public status (+496) into +44 and the under-defined bit set (+508) into
    /// +52. A v node entry (0x723a10) writes the public status (+216) into +44, and a p node entry (0x723a70) the
    /// public status (+256).
    pub(crate) fn toggle_status_caches(&mut self) -> bool {
        let Some(mut cache) = self.pgm.info_cache.take() else {
            return true;
        };
        for entry in &mut cache {
            let present = match entry.node {
                InfoNode::G(g) => self.g_nodes.get(g).map(|n| (n.status, Some(n.underdefined))),
                InfoNode::D(d) => self.d_nodes.get(d).map(|n| (n.status, None)),
                InfoNode::R(r) => self.r_nodes.get(r).map(|n| (n.status, None)),
                InfoNode::E(e) => self.e_nodes.get(e).map(|n| (n.status, None)),
                InfoNode::P(q) => self.p_nodes.nodes.get(q).map(|n| (n.status, None)),
                InfoNode::HighLevel(h) => self.pgm.nodes.get(h).map(|n| (n.status, None)),
            };
            if let Some((status, underdefined)) = present {
                entry.words[1] = status;
                if let Some(u) = underdefined {
                    entry.words[3] = u;
                }
            }
        }
        self.pgm.info_cache = Some(cache);
        true
    }

    /// `DCM2_idim_sys_manager::update_node_undo_statuses_from_internal_cache()` (0x8185a0) of slot 77 (0x810a40):
    /// with a nodes info cache (+2464), `update_node_info_from_cache` of each entry with a node
    /// (`DCM2_nodes_info_cache::update_node_info_from_cache`, 0x723f00), then the cache goes. The result is `true`
    /// with no cache, else `false` if an entry gives `false` (an entry whose node is gone is passed). O(n) in the
    /// entries, plus the root updates.
    ///
    /// Each entry writes its words back, then the two stored internal statuses: +84 gets the stored status of the
    /// entry (+28), and +88 the internal status of the entry (+24).
    ///
    /// - A g node (0x723b00): the previous public statuses (+500, +504) get +40 and +44, and the previous bit sets
    ///   (+512, +516) get +48 and +52. A circle (the types 2 and 12) with no good solved status, 11 thru 13
    ///   (`DCM2_inversions_wanted`, 0x461a50), gets `DCM2_discard_inversions` ([`Self::discard_inversions`]).
    /// - A v node (0x723b90): `set_finter_output_status` (+220) gets +40, and `set_fprevious_output_status` (+224)
    ///   gets +44. A high-level node is a v node.
    /// - A p node (0x723a80): +260 gets +40, and +252 gets +44.
    pub(crate) fn update_node_undo_statuses_from_internal_cache(&mut self) -> bool {
        let Some(cache) = self.pgm.info_cache.take() else {
            return true;
        };
        for entry in cache {
            let [a, b, c, d] = entry.words;
            let stored = [entry.stored, entry.status];
            match entry.node {
                InfoNode::G(g) => {
                    let Some(n) = self.g_nodes.get_mut(g) else { continue };
                    n.previous_status = [a, b];
                    n.previous_underdefined = [c, d];
                    let kind = self.geometry(g).kind;
                    let circle = kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE;
                    if circle && !matches!(self.s_status(g), 11..=13) {
                        self.discard_inversions(g);
                    }
                    self.g_nodes[g].stored_status = stored;
                }
                InfoNode::D(d) => {
                    let Some(n) = self.d_nodes.get_mut(d) else { continue };
                    n.previous_status = [a, b];
                    n.stored_status = stored;
                }
                InfoNode::R(r) => {
                    let Some(n) = self.r_nodes.get_mut(r) else { continue };
                    n.previous_status = [a, b];
                    n.stored_status = stored;
                }
                InfoNode::E(e) => {
                    let Some(n) = self.e_nodes.get_mut(e) else { continue };
                    n.previous_status = [a, b];
                    n.stored_status = stored;
                }
                InfoNode::P(q) => {
                    let Some(n) = self.p_nodes.nodes.get_mut(q) else {
                        continue;
                    };
                    n.previous_status = [b, a];
                    n.stored_status = stored;
                }
                InfoNode::HighLevel(h) => {
                    if let Some(n) = self.pgm.nodes.get_mut(h) {
                        n.previous_status = [a, b];
                        n.stored_status = stored;
                    }
                }
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::restore_temporary_node_statuses()` (0x818460) of slot 110
    /// (`restore_temporary_node_statuses`, 0x8114d0): with a temporary nodes info cache, each entry with a node gives
    /// its statuses back (`update_current_node_statuses_from_previous`, 0x724820), and the cache goes. The result is
    /// `false` with no cache. O(n) in the entries.
    ///
    /// The internal status goes into the slot of the apply state of the g2 globals of the partition of the node
    /// (`set_status(s, false)`, slot 29). A g node (0x723be0) first gets `set_output_status` of its public status
    /// (slot 68, which keeps the worse status) and its under-defined bit set (+508). `DCM2_g_node::set_status`
    /// (0x730f20) ignores the statuses 4, 5, 14, and 15. A d node, an r node, and an e node (0x723b90) first get
    /// `override_output_status` (slot 44: +216 becomes the status). A p node (0x723ac0) first gets +256. A high-level
    /// node is a v node: `gdb` measured the PGM model of the seed 4, where the slot writes back the internal status
    /// 16 of a loop node after the status 1 of `DCM2_v_node::initialise`.
    pub(crate) fn restore_temporary_node_statuses(&mut self) -> bool {
        let Some(cache) = self.pgm.temporary_cache.take() else {
            return false;
        };
        for entry in cache {
            match entry {
                NodeInfo::G {
                    g,
                    status,
                    public,
                    underdefined,
                } => {
                    if self.g_nodes.get(g).is_none() {
                        continue;
                    }
                    self.set_output_status(g, public);
                    self.g_nodes[g].underdefined = underdefined;
                    if !matches!(status, 4 | 5 | 14 | 15) {
                        let k = status_slot(self.partition_g2(self.partition_of(g)).apply_state.0);
                        self.g_nodes[g].s_status[k] = status;
                    }
                }
                NodeInfo::D { d, status, public } => {
                    if self.d_nodes.get(d).is_none() {
                        continue;
                    }
                    let k = status_slot(self.partition_g2(self.partition_of_d(d)).apply_state.0);
                    let node = &mut self.d_nodes[d];
                    node.status = public;
                    node.s_status[k] = status;
                }
                NodeInfo::R { r, status, public } => {
                    if self.r_nodes.get(r).is_none() {
                        continue;
                    }
                    let k = status_slot(self.partition_g2(self.partition_of_r(r)).apply_state.0);
                    let node = &mut self.r_nodes[r];
                    node.status = public;
                    node.s_status[k] = status;
                }
                NodeInfo::E { e, status, public } => {
                    if self.e_nodes.get(e).is_none() {
                        continue;
                    }
                    let k = status_slot(self.partition_g2(self.partition_of_e(e)).apply_state.0);
                    let node = &mut self.e_nodes[e];
                    node.status = public;
                    node.s_status[k] = status;
                }
                NodeInfo::P { p, status, public } => {
                    if self.p_nodes.nodes.get(p).is_none() {
                        continue;
                    }
                    let k = status_slot(self.partition_g2(self.partition_of_p(p)).apply_state.0);
                    let node = &mut self.p_nodes.nodes[p];
                    node.status = public;
                    node.s_status[k] = status;
                }
                NodeInfo::HighLevel { h, status, public } => {
                    if self.pgm.nodes.get(h).is_none() {
                        continue;
                    }
                    let k = self.high_level_status_slot();
                    let node = &mut self.pgm.nodes[h];
                    node.status = public;
                    node.s_status[k] = status;
                }
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::dynamically_update_roots()` (0x8184c0, slot 112): `DCM2_dynamic_root_update` (0x439b20)
    /// of each d node of the dimension list and of the system dimension list of each partition, from the head, with the
    /// g2 globals of the partition. The result is `true`. O(n) in the d nodes, plus the updates.
    pub(crate) fn dynamically_update_roots(&mut self) -> bool {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
            for list in lists {
                for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                    self.d_dynamic_root_update(d);
                }
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::are_external_constraints_satisfied(&satisfied, type)` (0x81e9d0) of slot 73
    /// (0x8108e0): `true` if each partition of the list, from the head, passes
    /// [`Self::external_constraints_satisfied_of`]. The walk stops at the first failure. O(n) in the nodes.
    pub(crate) fn external_constraints_satisfied(&mut self, kind: i32) -> bool {
        self.partition_list
            .clone()
            .into_iter()
            .all(|p| self.external_constraints_satisfied_of(p, kind))
    }

    /// `DCM2_idimension_system::are_external_constraints_satisfied(type)` (0x81e770) of the partition `p`. O(n) in
    /// the nodes of the partition.
    ///
    /// The option of slot 107 (`satisfied(option, 0, false)`) is 2 for the type 4, else 0. A node fails with the
    /// internal status (`DCM2_s_node::status` in the apply state of the g2 globals of `p`) 0 thru 3, 6 thru 9
    /// (`DCM2_not_consistent`, 0x7310c0), 10, or 16, and with the status 11 thru 15 if slot 107 gives `false`. The
    /// other statuses pass. The walks go from the head:
    ///
    /// 1. Each d node of the dimension list (+104) with no bit 1 of +296 (between fixed geometries) and a status that
    ///    is not 4.
    /// 2. Each high-level node (+2392) for which slot 121 (`a loop node`) is true (the three kinds): it fails only
    ///    with the status 11 thru 16 if slot 107 ([`Self::loop_node_satisfied`]) gives `false`.
    /// 3. Each r node of the radius list (+160), then each e node of the equation list (+184).
    ///
    /// `gdb` measured the PGM model of the seed 3587: in each call, the first d node of the dimension list has the
    /// status 1 or 8, and the result is `false`.
    ///
    /// # Panics
    ///
    /// For slot 107 of a loop centroid.
    fn external_constraints_satisfied_of(&mut self, p: Id<Partition>, kind: i32) -> bool {
        let option = if kind == 4 { 2 } else { 0 };
        let k = status_slot(self.partition_g2(p).apply_state.0);
        let fails = |status: i32, satisfied: &mut dyn FnMut() -> bool| {
            status <= 3 || (6..=10).contains(&status) || status == 16 || ((11..=15).contains(&status) && !satisfied())
        };
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let node = &self.d_nodes[d];
            if node.flags & D_BETWEEN_FIXED != 0 || node.s_status[k] == 4 {
                continue;
            }
            if fails(node.s_status[k], &mut || self.d_node_satisfied_option(d, option)) {
                return false;
            }
        }
        if p == self.main {
            for h in self.pgm.order.clone() {
                let status = self.pgm.nodes[h].s_status[k];
                if (11..=16).contains(&status) && !self.loop_node_satisfied(h) {
                    return false;
                }
            }
        }
        let radii = self.partitions[p]
            .radii
            .map(|l| nodes_of(&self.r_nodes, &self.r_lists, l));
        for r in radii.unwrap_or_default() {
            if fails(self.r_nodes[r].s_status[k], &mut || self.r_node_satisfied(r)) {
                return false;
            }
        }
        let equations = self.partitions[p]
            .equations
            .map(|l| nodes_of(&self.e_nodes, &self.e_lists, l));
        for e in equations.unwrap_or_default() {
            if fails(self.e_nodes[e].s_status[k], &mut || self.e_node_satisfied(e)) {
                return false;
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::fix_inverted_roots()` (0x818240) of slot 58 (0x810020): [`Self::fix_inverted_roots`]
    /// of each partition of the list, from the head. The slot gives 0. O(n) in the d nodes.
    pub(crate) fn fix_inverted_roots_of_manager(&mut self) {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            self.fix_inverted_roots(p);
        }
    }

    /// `DCM2_idim_sys_manager::output_inversions()` (0x818280) of slot 59 (0x8102f0): on each partition of the list,
    /// `DCM2_g_node_list::apply(DCM2_output_inversions)` (0x461890) on the resolved list (+72), which walks the members
    /// of a set after the set. The slot gives 0. O(n + b) in the nodes and their bonds, plus the root updates.
    ///
    /// The function acts only on a circle (the types 2 and 12). With the internal status 11, 12, or 13,
    /// `DCM2_apply_inversions` (0x461700) sends the inversion callbacks only if the manager globals byte +371 (the main
    /// solving loop of the PGM) is clear: slot 106 sets it before this slot. Else `DCM2_discard_inversions`
    /// ([`Self::discard_inversions`]). Refer to [`Self::output_inversions_of`].
    ///
    /// # Panics
    ///
    /// For a callback to the PGM frustum, as [`Self::output_inversions_of`].
    pub(crate) fn output_inversions_of_manager(&mut self) {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            self.output_inversions_of(p);
        }
    }

    /// `DCM2_g_node_list::apply(DCM2_output_inversions)` (0x461890) on the resolved list of the partition `p` (refer
    /// to [`Self::output_inversions_of_manager`]). O(n + b) in the nodes and their bonds, plus the root updates.
    ///
    /// A solved circle gets `DCM2_apply_inversions` (0x461700): with the manager globals byte +371 clear, an inverted
    /// circle (`DCM2_geometry::inverted`) sends `circle_inverted` to the application frustum (+32 bit 0, the
    /// application pointer) and to the PGM frustum (+32 bit 1, slot 65 of the profile manager), and a circle that
    /// `just_inverted` with the last status of the partition (+2820) sends `circle_just_inverted` to the two frustums
    /// (slot 66 of the profile manager). The wrappers are `DCM2_frustum_wrapper::circle_inverted` (0x560660) and
    /// `circle_just_inverted`.
    ///
    /// # Panics
    ///
    /// For a callback to the PGM frustum: the mock of the oracle has no answer for the slots 65 and 66 of the profile
    /// manager, thus the original stops there.
    pub(super) fn output_inversions_of(&mut self, p: Id<Partition>) {
        let sel = self.partitions[p].selector;
        for g in self.g_list_tree(self.partitions[p].resolved) {
            let kind = self.geometry(g).kind;
            if kind != GeometryKind::CIRCLE && kind != GeometryKind::FIXED_RADIUS_CIRCLE {
                continue;
            }
            if !matches!(self.s_status(g), 11..=13) {
                self.discard_inversions(g);
                continue;
            }
            if self.pgm.main_solving_loop {
                continue;
            }
            let geometry = self.geometry(g);
            let (app, frustum, pgm) = (geometry.app, !geometry.internal, geometry.pgm.frustum);
            let (inverted, just) = (geometry.inverted(), geometry.just_inverted(sel));
            if inverted {
                if frustum {
                    self.app.circle_inverted(app);
                }
                if pgm {
                    not_ported(
                        "circle_inverted of the PGM frustum (slot 65 of the profile manager) in DCM2_apply_inversions",
                        0x46_1700,
                    );
                }
            }
            if just {
                if frustum {
                    self.app.circle_just_inverted(app);
                }
                if pgm {
                    not_ported(
                        "circle_just_inverted of the PGM frustum (slot 66 of the profile manager) in \
                         DCM2_apply_inversions",
                        0x46_1700,
                    );
                }
            }
        }
    }

    /// `DCM2_idim_sys_manager::set_statuses()` (0x819630) of slot 81 (0x810bb0): [`Self::set_solved_statuses`] of
    /// each partition of the stack (`stack_partitions`), with its g2 globals. The result is `false` if one gives
    /// `false`. O(n) in the nodes.
    pub(crate) fn set_statuses_of_manager(&mut self) -> bool {
        let mut ok = true;
        for p in self.stack_partitions() {
            self.use_g2(p);
            ok &= self.set_solved_statuses(p);
        }
        ok
    }

    /// `DCM2_idim_sys_manager::check_constraints_satisfied(type, true)` (0x698a40) of slot 74 (0x810940):
    /// [`Self::check_constraints_satisfied`] of each partition of the list, from the head. The slot gives 0. O(p).
    pub(crate) fn check_constraints_satisfied_of_manager(&mut self, kind: i32) {
        for p in self.partition_list.clone() {
            self.check_constraints_satisfied(p, kind, true, false);
        }
    }

    /// `DCM2_idim_sys_manager::update_cache(g)` (0x8177e0) of slot 121 (`DCM2_profile_itf_impl::update_cache`,
    /// 0x8118d0): slot 45 of the node (`update_cache(true, true, all, 0)`, `update_g_cache`) with `all` set if
    /// the `e_status` (+2788) of the partition of the node is not 1. Then `reset_checkers` (0x68bc00): the re-evaluate
    /// checker and the dynamic evaluate checker go. A null node does nothing. O(1) and the cost of the refresh.
    pub fn pgm_update_g_cache(&mut self, g: Option<Id<GNode>>) {
        let Some(g) = g else {
            return;
        };
        let p = self.partition_of(g);
        let all = self.partitions[p].e_status != 1;
        self.update_g_cache(g, all, 0);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }
}

/// The bit 1 of the d node flags +296: the d node is between fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;

#[cfg(test)]
mod tests {
    use crate::pgm::InfoNode;
    use crate::pgm::hub::tests::loop_system;
    use crate::system::test_app::Shape;

    /// A system with a point coincident with a circle, and a loop length of the circle.
    fn system() -> (
        crate::system::System<crate::system::test_app::TestApp>,
        Vec<crate::model::arena::Id<crate::system::nodes::GNode>>,
    ) {
        let shapes = [Shape::Circle([0.0, 0.0], 2.0), Shape::Point([2.0, 0.0])];
        let (s, g, _) = loop_system(&shapes, &[(0, 1)], (None, 0, None));
        (s, g)
    }

    #[test]
    fn the_nodes_info_cache_toggles_and_writes_back_the_statuses() {
        let (mut s, g) = system();
        let p = s.main;
        s.g_nodes[g[1]].status = 11;
        s.g_nodes[g[1]].previous_status = [5, 6];
        s.g_nodes[g[1]].stored_status = [7, 8];
        s.g_nodes[g[1]].s_status = [13, 16, 16];
        let mut cache = Vec::new();
        s.cache_node_statuses(p, &mut std::collections::HashSet::new(), &mut cache);
        let entry = cache
            .iter()
            .find(|e| e.node == InfoNode::G(g[1]))
            .copied()
            .expect("the point has an entry");
        assert_eq!(
            (entry.status, entry.stored, entry.words[0], entry.words[1]),
            (13, 7, 11, 6)
        );
        s.pgm.info_cache = Some(cache);
        s.g_nodes[g[1]].status = 3;
        assert!(s.toggle_status_caches());
        assert!(s.update_node_undo_statuses_from_internal_cache());
        assert!(s.pgm.info_cache.is_none(), "slot 77 deletes the cache");
        let node = &s.g_nodes[g[1]];
        assert_eq!(
            node.previous_status,
            [11, 3],
            "+500 gets +40 and +504 the toggled status"
        );
        assert_eq!(
            node.stored_status,
            [7, 13],
            "+84 gets +28 and +88 the cached internal status"
        );
    }

    #[test]
    fn the_resolve_writes_its_statuses_into_the_entries_of_new_nodes() {
        let (mut s, g) = system();
        let p = s.main;
        // `gdb` measured the pgm seed 45: slot 51 caches the point of app#12 with the constructor statuses 16 and 16.
        // `end_of_resolve` of slot 70 gives the point 11, and slot 77 then writes +84 = +88 = 11.
        s.g_nodes[g[1]].s_status = [16, 16, 16];
        s.g_nodes[g[1]].stored_status = [16, 16];
        s.g_nodes[g[0]].s_status = [10, 16, 16];
        s.g_nodes[g[0]].stored_status = [11, 16];
        let mut cache = Vec::new();
        s.cache_node_statuses(p, &mut std::collections::HashSet::new(), &mut cache);
        s.pgm.info_cache = Some(cache);
        s.update_info_entries_from_current(&[(InfoNode::G(g[1]), 11), (InfoNode::G(g[0]), 12)]);
        assert!(s.update_node_undo_statuses_from_internal_cache());
        assert_eq!(s.g_nodes[g[1]].stored_status, [11, 11]);
        assert_eq!(
            s.g_nodes[g[0]].stored_status,
            [11, 10],
            "an entry whose statuses are not 16 or 1 keeps them"
        );
    }

    #[test]
    fn the_external_constraints_fail_with_an_unsolved_dimension_and_pass_a_status_4() {
        let (mut s, _) = system();
        let d = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, s.partitions[s.main].dimensions)[0];
        // `gdb` measured the PGM model of the seed 3587: the first d node has the status 1 or 8, and the result is 0.
        s.d_nodes[d].s_status = [1, 16, 16];
        s.pgm.order.clear();
        assert!(!s.external_constraints_satisfied(0));
        s.d_nodes[d].s_status = [8, 16, 16];
        assert!(!s.external_constraints_satisfied(0));
        s.d_nodes[d].s_status = [4, 16, 16];
        assert!(s.external_constraints_satisfied(0));
    }
}
