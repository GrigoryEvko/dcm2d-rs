//! The slots of the interface that erase a node or change its fixed state: slot 19 `erase(d)`
//! (`DCM2_profile_itf_impl::erase`, 0x80f220) and slot 125 `set_fixed(g, fixed)` (0x80e830).

use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::NodeType;

use super::interface::DArg;
use super::loops::HighLevelD;
use super::not_ported;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::delete::l_handle;
use crate::system::nodes::{FixedState, GNode};

/// The changed status that `erase_node` writes into the partition (+2776): "not known, calculate it again".
const CHANGED_NOT_KNOWN: i32 = 4;

impl<F: Application> System<F> {
    /// Slot 125 `set_fixed(g, fixed)` (0x80e830). The status of the slot is always 0. O(1) plus the callbacks.
    ///
    /// If the fixed state (+140) is not 0 (`FIXED`) and `fixed` is set, or if it is 0 and `fixed` is clear, slot 86
    /// of the node (`DCM2_g_node::fix`, 0x5f74f0) changes the state. Different from `DCM_fix`, the slot does not reset
    /// the partition, does not push it on the repartition stack, and keeps the two checkers.
    ///
    /// # Panics
    ///
    /// For a change of a node of a solved partition (`e_status` not 0). The pgm seed 1383 fixes a spline of a solved
    /// partition, then `DCM_fix_p` resets the partition, and the order of the resolved list after the next
    /// `DCM_re_evaluate` is not that of the original. `DCM2_g_node::now_fixed` (0x5e5a40) acts on the active types
    /// tables of the solved partition, which `DCM_fix` resets first; the cause is not measured.
    pub fn pgm_set_fixed(&mut self, g: Id<GNode>, fixed: bool) {
        if (self.g_nodes[g].fixed != FixedState::FIXED) == fixed {
            if self.partitions[self.partition_of(g)].e_status != 0 {
                not_ported(
                    "set_fixed of a g node of a solved partition (DCM2_g_node::fix with no reset, now_fixed)",
                    0x80_e830,
                );
            }
            self.fix_node(g);
        }
    }

    /// Slot 19 `erase(d)` (0x80f220). The status of the slot is always 0. O(n) in the nodes of the partition (the
    /// reset).
    ///
    /// Slot 168 of the d node (`pgm_high_level_d_node`) tells if it is a high-level PGM d node. For such a node, the
    /// application pointer (+312, the node of slot 169) becomes null. For another d node,
    /// `DCM2_idim_sys_manager::change_app_pointer(d, null)` (0x693ad0) writes null into the pointer of its frustum data.
    /// Then `DCM2_idim_sys_manager::erase(d)` (0x691e10): refer to [`Self::erase_d`] and
    /// [`Self::erase_high_level_d`].
    ///
    /// A d node of a partition gets its `erased_node` callback with the null pointer: `DCM2_high_frustum_wrapper::
    /// erased_node` (0x61d6e0) reads the pointer after the change. A d node of the PGM frustum (the flag 0x20 of its
    /// dimension data, the slots 8 thru 10 of the interface) sends slot 25 of the profile manager in its place.
    pub fn pgm_erase_d(&mut self, d: DArg) {
        match d {
            DArg::Loop(h) => {
                self.pgm.nodes[h].app = AppPtr::NULL;
                self.erase_high_level_d(h);
            }
            DArg::D(d) => {
                self.change_pointer_d(d, AppPtr::NULL);
                self.erase_d(d);
            }
        }
    }

    /// `DCM2_idim_sys_manager::erase(DCM2_d_node *)` (0x691e10) of the high-level node `h`. O(n) in the nodes of the
    /// main partition (the reset), plus O(e) in the edges of the node.
    ///
    /// The tests of the manager pass: the node has no dimension data (slot 40), the base `allowed_to_erase` gives 1,
    /// and slot 168 is true. Slot 28 of the node gives the partition of its high-level list, which is the main
    /// partition in the port. Then `set_requires_partitioning`, and `erase_node` (0x642710): `reset(1, 0, 1, 0)`, slot
    /// 21 of the node, and the changed status 4. Then the delete of the two checkers.
    ///
    /// Slot 21 of a loop node, `DCM2_pgm_loop_d_node::erase` (0x828a60):
    ///
    /// 1. A variable (+400) loses its link to the node (+544 of the variable). The port has no variable.
    /// 2. The object +304 (slot 20 with null, null, then its delete) is null for a loop node.
    /// 3. `DCM2_high_level_pgm_d_node::erase` (0x80e290): `erasing` of the manager (no state in the port), then slot
    ///    55 (`erased_node`, 0x80db80): `DCM2_high_frustum_wrapper::erased_node` (0x61d6e0) with no dimension data
    ///    and with a profile manager. With an application pointer (+312), slot 25 of the profile manager. With a
    ///    frustum pointer (+320, `app_pointer`), slot 121 (`a_pgm_loop_d_node`, 0x82ba10) is true, thus the
    ///    application frustum gets `erased_node(1, h, frustum)`.
    /// 4. `DCM2_v_node::erase` (0xb865d0): the node leaves the high-level list, and the destructor (0x82a190) calls
    ///    `clear_edges` (0x82a0b0).
    ///
    /// # Panics
    ///
    /// If the node keeps its hub after the reset, has a variable, or has an application pointer (slot 25 of the
    /// profile manager has no port).
    pub fn erase_high_level_d(&mut self, h: Id<HighLevelD>) {
        let p = self.main;
        self.set_requires_partitioning(p);
        self.reset_with(p, true, false, true, false);
        let node = &self.pgm.nodes[h];
        if node.hub.is_some() {
            not_ported(
                "the erase of a loop d node whose hub stays after the reset (DCM2_pgm_loop_d_node::erase)",
                0x82_8a60,
            );
        }
        if node.variable.is_some() {
            not_ported(
                "the erase of a loop d node with a variable (+400, DCM2_pgm_loop_d_node::erase)",
                0x82_8a60,
            );
        }
        if !node.app.is_null() {
            not_ported(
                "the erased_node of a high-level d node with an application pointer (slot 25 of the profile manager)",
                0x61_d6e0,
            );
        }
        let frustum = node.frustum;
        if !frustum.is_null() {
            self.app.erased_node(NodeType::DNode, l_handle(h), frustum);
        }
        self.pgm.order.retain(|&other| other != h);
        self.clear_loop_edges(h);
        self.pgm.nodes.remove(h);
        self.partitions[p].changed_status = CHANGED_NOT_KNOWN;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// The PGM d list (+2392) of `DCM2_idimension_system::erase_all()` (0x630fb0): slot 21 of the head until the list
    /// is empty. O(n) in the high-level nodes, plus O(e) in their edges.
    ///
    /// Slot 21 of a loop node is `DCM2_pgm_loop_d_node::erase` (0x828a60) with no reset and no change of the pointers
    /// (refer to [`Self::erase_high_level_d`] for its steps). `DCM2_high_frustum_wrapper::erased_node` (0x61d6e0) of a
    /// node with no dimension data acts only with a profile manager (manager globals +344): with an application
    /// pointer (+312), slot 25 of the profile manager with (1, node), and the register rcx holds +312 at the call
    /// (0x61d780). Then, with a frustum pointer (+320, `app_pointer`), slot 121 (`a_pgm_loop_d_node`, 0x82ba10) is
    /// true, thus the application frustum gets `erased_node(1, node, frustum)`. Measured in the `pgm` seed 419: the
    /// delete of the dimension system sends `pgm.25(1, ptr#71, app#84)` and `erased_node(1, ptr#72, app#84)` for each
    /// loop node, from the head of the list, after the d nodes and before the r nodes. The new pointer number comes
    /// from the mock, whose slot 25 forgets the number of the node.
    ///
    /// # Panics
    ///
    /// For a node that keeps its hub or that has a variable (+400).
    pub(crate) fn erase_all_high_level(&mut self) {
        while let Some(&h) = self.pgm.order.first() {
            let node = &self.pgm.nodes[h];
            if node.hub.is_some() {
                not_ported(
                    "the erase of a loop d node whose hub stays in erase_all (DCM2_pgm_loop_d_node::erase)",
                    0x82_8a60,
                );
            }
            if node.variable.is_some() {
                not_ported(
                    "the erase of a loop d node with a variable (+400, DCM2_pgm_loop_d_node::erase)",
                    0x82_8a60,
                );
            }
            let (app, frustum) = (node.app, node.frustum);
            if let Some(manager) = self.pgm.shared_manager() {
                if !app.is_null() {
                    self.app.send_frustum_reads();
                    manager.pgm_erased_node(1, l_handle(h), app);
                }
                if !frustum.is_null() {
                    self.app.erased_node(NodeType::DNode, l_handle(h), frustum);
                }
            }
            self.pgm.order.remove(0);
            self.clear_loop_edges(h);
            self.pgm.nodes.remove(h);
        }
    }
}
