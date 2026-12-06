//! The manager functions of the slots of the evaluate script between `set_starting_positions` and the internal
//! evaluate: 69 (`ensure_dcm_internal_bonds`), 67 (`reset_geometry_transforms`), 68 (`reset_output_statuses`), 89
//! (`regenerate_parametrics_and_splines`), 112 (`dynamically_update_roots`), 114 (`set_all_bond_roots`), and 109
//! (`store_temporary_node_statuses`).
//!
//! The slots 69, 67, 68, and 89 run in the scope of a `DCM2_internal_evaluate_manager(globals, true)` (0x553080): the
//! manager globals byte +33 is set during the call if the geometry positions cache exists
//! ([`super::Pgm::in_pgm_internal_evaluate`]).

use dcm_frustum::app::Application;

use super::not_ported;
use crate::model::dimension::flags;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;

impl<F: Application> System<F> {
    /// Run `work` in the scope of `DCM2_internal_evaluate_manager(globals, true)` (0x553080, the destructor 0x5530b0).
    fn in_internal_evaluate_manager<T>(&mut self, work: impl FnOnce(&mut Self) -> T) -> T {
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
    /// reset_output_statuses` of each partition of the list writes 0 into the public status of the g nodes of the
    /// resolved, the unknown, and the unresolved list (+496), of the d nodes of the dimension and the system dimension
    /// list, of the r nodes of the radius, the auto-dimension, and the system radius list, and of the e nodes of the
    /// two e node lists (+216). The result is `true`. O(n) in the nodes.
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
                    .flat_map(|list| nodes_of(&s.g_nodes, &s.g_lists, list))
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

    /// `DCM2_idim_sys_manager::regenerate_parametrics_splines_and_conics(2, false)` (0x8192b0, slot 89): on each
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
    /// effect. `special_case_pp_on_l_row_d_node` (0x81d730) gives null, then slot 60 (`set_root_number(1)`,
    /// [`Self::set_root_number_ref`]) and, with no bit 0x40 (`ALIGNMENT_SPECIFIED`) in the flag word of the data,
    /// `set_circle_root` ([`Self::set_circle_root`]).
    ///
    /// # Panics
    ///
    /// For a DISTANCE between two points with a numerical g node in the resolved list (+72): the special case of a
    /// row of `special_case_pp_on_l_row_d_node` and `set_root_number_for_pp_on_l_row_d_node` (0x81d7f0) have no port.
    pub(crate) fn set_all_bond_roots(&mut self) -> bool {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            let numerical = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved)
                .into_iter()
                .any(|g| self.g_nodes[g].subdiagram.is_some());
            let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
            for list in lists {
                for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                    let [h1, h2] = self.d_nodes[d].bonds;
                    let point = |s: &Self, h| s.geometry(s.bonds[h].g_node).kind == GeometryKind::POINT;
                    if numerical
                        && self.d_nodes[d].kind == ConstraintKind::DISTANCE
                        && point(self, h1)
                        && point(self, h2)
                    {
                        not_ported(
                            "special_case_pp_on_l_row_d_node of a DISTANCE between two points in a subdiagram \
                             (set_d_root_numbers)",
                            0x81_d730,
                        );
                    }
                    self.set_root_number_ref(d, 1);
                    if self.d_nodes[d].data.flags & flags::ALIGNMENT_SPECIFIED == 0 {
                        self.set_circle_root(d);
                    }
                }
            }
        }
        true
    }

    /// `DCM2_idim_sys_manager::store_temporary_node_statuses()` (0x8183b0) of slot 109
    /// (`store_temporary_node_statuses`, 0x811480). The result is `true`. O(1).
    ///
    /// The old temporary nodes info cache (manager +2472) goes, and its destructor clears the temporary cache pointer
    /// of each node in it. The new cache (its byte +0 is 1) gets one entry for each node of the lists of each partition
    /// (`cache_node_statuses`, 0x815280): the status of the state and the stored statuses of the node, and the node
    /// gets the entry as its temporary cache pointer. `cache_node_info` (0x7243e0) gives `false` only for a node that
    /// has a temporary cache pointer, which no node has after the destructor. Only slot 110
    /// (`restore_temporary_node_statuses`, 0x8114d0) reads the entries, and it has no port: thus the port keeps only
    /// the existence of the cache ([`super::Pgm::temporary_cache`]).
    pub(crate) fn store_temporary_node_statuses(&mut self) -> bool {
        self.pgm.temporary_cache = true;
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
}
