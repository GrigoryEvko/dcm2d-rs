//! The interface `DCM2_profile_itf_impl` as the profile manager calls it during its solves: the trait [`Interface`],
//! which the system implements.
//!
//! Each method is one slot of the interface (refer to [`super::SLOTS`]) and gives the status of the slot: 0 for
//! success and 2 for a failure (`2 * (ok ^ 1)`). A slot with no port is [`Interface::slot_without_port`], which stops
//! with the name and the address of the slot. The trait is object safe: the profile manager gets `&mut dyn Interface`
//! and does not know the type of the application of the system.

use dcm_frustum::app::Application;
use dcm_types::enums::EvaluationType;
use dcm_types::ffi;

use super::{not_ported, slot_not_ported};
use crate::model::arena::Id;
use crate::system::refresh::ManagerCall;
use crate::system::{Partition, System};

/// The option 17701 (`FV77_CP_VECTORS`): the slots 48 and 49 do no work while it is on (the default).
const OPTION_CP_VECTORS: i32 = 17_701;

/// The interface as the solves of the profile manager call it.
pub trait Interface {
    /// Slot 41 `inform_dcm_of_pgm_compute_start(type, &evaluation)` (0x80f980): the status and the
    /// `DCM_evaluation_type` of the output.
    fn inform_dcm_of_pgm_compute_start(&mut self, kind: i32) -> (u8, i32);

    /// Slot 106 `set_pgm_main_solving_loop_flag(flag)` (0x80e4b0): the manager globals byte +371.
    fn set_pgm_main_solving_loop_flag(&mut self, flag: bool);

    /// Slot 46 `update_geometry_cache(type)` (0x80faf0).
    fn update_geometry_cache(&mut self, kind: i32) -> u8;

    /// Slot 47 `update_loop_parametric_cache(type)` (0x80fb50).
    fn update_loop_parametric_cache(&mut self, kind: i32) -> u8;

    /// Slot 48 `all_splines_update(type)` (0x80fbb0).
    fn all_splines_update(&mut self, kind: i32) -> u8;

    /// Slot 49 `all_conics_update()` (0x8144f0).
    fn all_conics_update(&mut self) -> u8;

    /// Slot 50 `update_dimension_cache(type)` (0x80fc50).
    fn update_dimension_cache(&mut self, kind: i32) -> u8;

    /// Slot 52 `update_equation_cache(type)` (0x80fcb0).
    fn update_equation_cache(&mut self, kind: i32) -> u8;

    /// Slot 51 `cache_geometry_positions(a1, a2)` (0x80fd10).
    fn cache_geometry_positions(&mut self, a1: bool, a2: bool) -> u8;

    /// A slot that the solves of the profile manager call, and that has no port.
    ///
    /// # Panics
    ///
    /// Always, with the text of [`super::slot_stop_text`].
    fn slot_without_port(&mut self, index: usize) -> ! {
        slot_not_ported(index)
    }
}

/// Return the status of a slot that makes it from a `bool`: `2 * (ok ^ 1)`.
const fn status(ok: bool) -> u8 {
    if ok { 0 } else { 2 }
}

/// Return the manager call of a `DCM2_evaluate_type` (`CSWTCH_1648` at 0xba3170 for the types 2 thru 7, else 0).
const fn manager_call(kind: i32) -> ManagerCall {
    ManagerCall(match kind {
        2 | 3 => 1,
        4 => 2,
        5 => 4,
        6 => 3,
        7 => 6,
        _ => 0,
    })
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::on_pgm_compute_start(type, &evaluation)` (0x81d540). O(n) in the nodes.
    ///
    /// The manager globals byte +370 becomes 1, then `partition()` (with an active PGM: the merge of all partitions)
    /// and the stack of the partitions. The type 1 always solves: the reset of the manager (slot 13, `reset(true,
    /// true)` 0x689710: the two checkers go, and each partition of the list gets `reset(true, false, true, true)`), the
    /// evaluation type `DCM_FULL_EVAL`, `set_status_slots_from_current` (0x81d3e0) and
    /// `erase_second_order_flip_nodes` (0x634900) on each partition. `check_all_flags_released` gives no change.
    ///
    /// # Panics
    ///
    /// For a type other than 1: the tests of the last evaluate type of each partition (+2800) have no port.
    fn on_pgm_compute_start(&mut self, kind: i32) -> EvaluationType {
        self.pgm.in_compute = true;
        self.partition();
        if kind != 1 {
            not_ported(
                "on_pgm_compute_start of a type other than 1 (the last evaluate type +2800 of each partition)",
                0x81_d540,
            );
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        for p in self.partition_list.clone() {
            self.reset_with(p, true, false, true, true);
        }
        for p in self.partition_list.clone() {
            self.set_status_slots_from_current(p);
        }
        for p in self.partition_list.clone() {
            self.erase_second_order_flip_nodes(p);
        }
        EvaluationType::FullEval
    }

    /// `DCM2_idimension_system::set_status_slots_from_current()` (0x81d3e0): `DCM2_s_node::set_status_slots_from_current`
    /// (0x9d6530) of each s node of the lists of the partition: the internal status of the slot of the apply state
    /// goes into the three slots and into the two stored statuses. O(n) in the nodes.
    ///
    /// The function reads no node, thus the sequence of the lists does not change the result. The port changes each
    /// node of the partition `p`.
    fn set_status_slots_from_current(&mut self, p: Id<Partition>) {
        self.use_g2(p);
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        let g_nodes: Vec<_> = self.g_nodes.iter().map(|(g, _)| g).collect();
        for g in g_nodes {
            if self.partition_of(g) != p {
                continue;
            }
            let node = &mut self.g_nodes[g];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let d_nodes: Vec<_> = self.d_nodes.iter().map(|(d, _)| d).collect();
        for d in d_nodes {
            if self.partition_of_d(d) != p {
                continue;
            }
            let node = &mut self.d_nodes[d];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let single = self.partition_list.len() == 1;
        if !single && (self.r_nodes.iter().next().is_some() || self.e_nodes.iter().next().is_some()) {
            not_ported(
                "set_status_slots_from_current of the r nodes and the e nodes of two or more partitions",
                0x81_d3e0,
            );
        }
        let r_nodes: Vec<_> = self.r_nodes.iter().map(|(r, _)| r).collect();
        for r in r_nodes {
            let node = &mut self.r_nodes[r];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let e_nodes: Vec<_> = self.e_nodes.iter().map(|(e, _)| e).collect();
        for e in e_nodes {
            let node = &mut self.e_nodes[e];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
        let p_nodes: Vec<_> = self.p_nodes.nodes.iter().map(|(n, _)| n).collect();
        if !single && !p_nodes.is_empty() {
            not_ported(
                "set_status_slots_from_current of the p nodes of two or more partitions",
                0x81_d3e0,
            );
        }
        for n in p_nodes {
            let node = &mut self.p_nodes.nodes[n];
            node.s_status = [node.s_status[k]; 3];
            node.stored_status = [node.s_status[k]; 2];
        }
    }

    /// `DCM2_idimension_system::erase_second_order_flip_nodes()` (0x634900): the f nodes of the list +208 with the
    /// byte +52 go. Only `mark_second_order_flip_nodes` (0x6348d0) of a PGM compute sets the byte, and it has no port.
    /// O(f) in the f nodes.
    ///
    /// # Panics
    ///
    /// For an f node with the byte +52.
    fn erase_second_order_flip_nodes(&mut self, p: Id<Partition>) {
        if self.partitions[p].flips.iter().any(|&f| self.f_nodes[f].second_order) {
            not_ported("erase_second_order_flip_nodes with a second order f node", 0x63_4900);
        }
    }

    /// `DCM2_idim_sys_manager::cache_geometry_positions(a1, a2)` (0x8218e0). The result is `true`. O(n) in the nodes.
    ///
    /// Outside an internal evaluate of the PGM (manager globals byte +24 is 0): with `a1`, each partition of the stack
    /// gets `splines_and_conics_inter_eq_current(true)` (0x63c6a0) and `splines_and_conics_previous_eq_current(true,
    /// true)` (0x63c620). Then the stack form (0x821610): the evaluation object of the main partition (+3280) is null in
    /// the port. With `a2` false the manager makes a new nodes info cache (+2464), and with `a1` new geometry and help
    /// point positions caches (manager globals +352 and +360). Then each partition of the stack gets
    /// `DCM2_idimension_system::cache_geometry_positions(gpc, hpc, true)` (0x821400): `initialise_for_resolve(false)`
    /// (0x6382d0) on the resolved list, the unknown list, and the unresolved list, and `initialise_help_point_transforms`
    /// on the dimension lists, then the copies of the positions into the caches, and `cache_node_statuses` (0x815280).
    /// The port keeps no content of the caches ([`super::Pgm::positions_cache`]). The entry of a geometry
    /// (`DCM2_geometry_positions_cache::cache_geometry_position`) reads the position and writes it back into the
    /// geometry (`set_fvalue`) after the identity transforms of `initialise_for_resolve`: `gdb` on the `pgm` session of
    /// the seed 1948 showed that each `set_fvalue` of slot 51 keeps the bits of the point.
    ///
    /// # Panics
    ///
    /// For the other paths: `a2` true, or `a1` false (the stores of the positions into existing caches,
    /// `store_from_fvalues`), a help object at an end of a d node, and a variable g node.
    fn cache_geometry_positions_of_manager(&mut self, a1: bool, a2: bool) -> bool {
        if !a1 || a2 {
            not_ported(
                "DCM2_idim_sys_manager::cache_geometry_positions other than (true, false)",
                0x82_1610,
            );
        }
        let stack = self.stack_partitions();
        for &p in &stack {
            self.use_g2(p);
            self.drag_splines_inter_eq_current(p);
            self.splines_and_conics_previous_eq_current(p);
        }
        self.pgm.positions_cache = true;
        for &p in &stack {
            self.use_g2(p);
            let partition = &self.partitions[p];
            let lists = [partition.resolved, partition.unknown, partition.unresolved];
            for list in lists {
                self.initialise_for_resolve(list, false);
            }
            self.initialise_help_point_transforms(p);
            self.assert_no_cached_help_points(p);
            let variables = lists
                .into_iter()
                .flat_map(|list| self.g_list_tree(list))
                .any(|g| self.is_variable_g(g));
            if variables {
                not_ported(
                    "the cache of a variable g node in cache_geometry_positions \
                     (DCM2_variable_g_node::cache_geometry_position)",
                    0x82_5020,
                );
            }
        }
        true
    }

    /// The help point part of `DCM2_idimension_system::cache_geometry_positions` (0x821400):
    /// `DCM2_d_node_list::cache_help_point_positions` on the dimension lists gives each help object of an end a cache
    /// entry (`DCM2_help_point_positions_cache::cache_help_point_position`, 0x6191c0), which writes the help object
    /// (its +40 and its slot 40). O(n) in the d nodes.
    ///
    /// # Panics
    ///
    /// For a d node with a help object at an end: the entries and their writes have no port.
    fn assert_no_cached_help_points(&self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        let lists = [partition.dimensions, partition.system_dimensions];
        let help = lists
            .into_iter()
            .flat_map(|list| crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list))
            .any(|d| {
                let node = &self.d_nodes[d];
                core::iter::once(&node.data)
                    .chain(node.internal.as_deref())
                    .any(|data| (0..2).any(|i| data.parameters[i].is_some() || data.vectors[i].is_some()))
            });
        if help {
            not_ported(
                "the help point positions cache of cache_geometry_positions (DCM2_dim_end::cache_help_point_positions)",
                0x61_91c0,
            );
        }
    }

    /// `DCM2_idim_sys_manager::update_cache(stack, call, type, mask)` (0x69a3a0) for the PGM: the refresh of the
    /// stack of the partitions with the update type `update_type` (refer to `update_cache_ok` in the module
    /// `refresh`), and the frustum reads of the refresh. O(n) in the nodes.
    fn pgm_update_cache(&mut self, kind: i32, update_type: u32, mask: u32) {
        let stack = self.stack_partitions();
        let old = std::mem::replace(&mut self.pgm.update_type, update_type);
        self.update_cache(&stack, manager_call(kind), mask);
        self.pgm.update_type = old;
        self.send_frustum_reads();
    }
}

impl<F: Application> Interface for System<F> {
    fn inform_dcm_of_pgm_compute_start(&mut self, kind: i32) -> (u8, i32) {
        let evaluation = self.on_pgm_compute_start(kind);
        self.send_frustum_reads();
        (status(true), ffi::DCM_evaluation_type::from(evaluation).0)
    }

    fn set_pgm_main_solving_loop_flag(&mut self, flag: bool) {
        self.pgm.main_solving_loop = flag;
    }

    /// `DCM2_idim_sys_manager::update_geometry_cache_for_PGM(type, 2)` (0x818000): the manager globals byte +372 is 1
    /// during the refresh of the geometries (the mask 1) with the update type 2.
    fn update_geometry_cache(&mut self, kind: i32) -> u8 {
        self.pgm.geometry_update = true;
        self.pgm_update_cache(kind, 2, 1);
        self.pgm.geometry_update = false;
        status(true)
    }

    /// `update_geometry_cache_for_PGM(type, 1)` (0x818000): the update type 1 refreshes only the loop parametrics.
    fn update_loop_parametric_cache(&mut self, kind: i32) -> u8 {
        self.pgm.geometry_update = true;
        self.pgm_update_cache(kind, 1, 1);
        self.pgm.geometry_update = false;
        status(true)
    }

    /// With the option 17701 on, the status 0 and no work. Else `DCM2_idim_sys_manager::all_splines_update` (0x823150).
    fn all_splines_update(&mut self, _kind: i32) -> u8 {
        if self.globals.options.get(OPTION_CP_VECTORS) != 0 {
            return 0;
        }
        not_ported(
            "DCM2_idim_sys_manager::all_splines_update with the option 17701 off",
            0x82_3150,
        )
    }

    /// With the option 17701 on, the status 0 and no work. Else `DCM2_idim_sys_manager::all_conics_update` (0x8232e0).
    fn all_conics_update(&mut self) -> u8 {
        if self.globals.options.get(OPTION_CP_VECTORS) != 0 {
            return 0;
        }
        not_ported(
            "DCM2_idim_sys_manager::all_conics_update with the option 17701 off",
            0x82_32e0,
        )
    }

    /// `DCM2_idim_sys_manager::update_dimension_cache_for_PGM(type)` (0x8180c0): the refresh with the mask 2.
    fn update_dimension_cache(&mut self, kind: i32) -> u8 {
        self.pgm_update_cache(kind, 0, 2);
        status(true)
    }

    /// `DCM2_idim_sys_manager::update_equation_cache_for_PGM(type)` (0x818170): the refresh with the mask 8.
    fn update_equation_cache(&mut self, kind: i32) -> u8 {
        self.pgm_update_cache(kind, 0, 8);
        status(true)
    }

    fn cache_geometry_positions(&mut self, a1: bool, a2: bool) -> u8 {
        status(self.cache_geometry_positions_of_manager(a1, a2))
    }
}
