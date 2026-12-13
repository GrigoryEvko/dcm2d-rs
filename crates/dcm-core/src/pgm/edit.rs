//! The edit slots of the interface that change a node or a partition with no solve: 12 `set_rigidity`, 26
//! `restore_all_application_bonds`, 95 `internal_undo`, 97 `undo_geometry_and_help_point_positions`, 115
//! `set_constraint`, 122 `set_status`, and 198 `reset`.
//!
//! The earlier differences after slot 95 (task C.1ou: the internal status 15 or 1 in place of 10 after
//! `internal_undo(DCM_UNDO_TO_PREVIOUS)`) had two causes in the solve before the undo, both measured with `gdb` (task
//! C.1pq): the entries of the nodes info cache of slot 51 that `end_of_resolve` updates
//! (`System::update_info_entries_from_current`, the seed 45), and the members of a set that the numeric resolve gives
//! the status 11 (`DCM2_set_g_node::resolve_numerically`, the seeds 500 and 3341).

use dcm_frustum::app::Application;
use dcm_types::enums::UndoMode;

use super::interface::DArg;
use super::not_ported;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::edit::status_slot;

/// Bit 11 of the flag word +296 of a d node: `DCM2_d_node::set_pgm_redundant_bond` (0x40b270) writes it
const PGM_REDUNDANT_BOND: u32 = 0x800;

/// The internal status of a bond that slot 24 (`remove_application_bond`) removed
const REMOVED_BOND_STATUS: i32 = 15;

/// A d node argument of a slot that also takes an r node: slot 28, slot 44, and slot 50 are slots of `DCM2_v_node`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum VArg {
    /// A high-level PGM d node or a d node of a partition
    D(DArg),
    /// An r node
    R(crate::model::arena::Id<crate::system::nodes::RNode>),
}

impl<F: Application> System<F> {
    /// Slot 12 `set_rigidity(d, rigid)` (0x813a60). The status is always 0. O(1).
    ///
    /// For a high-level node (slot 168), `DCM2_high_level_pgm_d_node::set_pgm_rigidity` (0x80e110): the byte +344
    /// gets `rigid`, then slot 38 (the base `set_rigidity`, 0x80db70) gives `DCM2_v_node::set_rigid_flag`, the bit 0
    /// of +232. Each other d node does not change.
    pub fn pgm_set_rigidity(&mut self, d: DArg, rigid: bool) {
        if let DArg::Loop(h) = d {
            let node = &mut self.pgm.nodes[h];
            node.flag_344 = rigid;
            node.rigid = rigid;
        }
    }

    /// Slot 122 `set_status(d, status)` (0x80e770): slot 44 of the node, `DCM2_v_node::set_foutput_status` (0xb853e0,
    /// the slot of the vtables of the d node 0xe055f8 and of the r node 0xe0fa80), writes the public status +216. The
    /// status of the slot is 0. O(1).
    pub fn pgm_set_public_status(&mut self, v: VArg, status: i32) {
        match v {
            VArg::D(DArg::Loop(h)) => self.pgm.nodes[h].status = status,
            VArg::D(DArg::D(d)) => self.d_nodes[d].status = status,
            VArg::R(r) => self.r_nodes[r].status = status,
        }
    }

    /// Slot 115 `set_constraint(d)` (0x8116a0): `DCM2_idim_sys_manager::set_constraint(d)` (0x8163e0). The result
    /// is `true`. O(1) plus the refresh of the node.
    ///
    /// Slot 50 of the node (`update_cache(full)`) with `full` true if the `e_status` (+2788) of its partition (slot
    /// 28) is not 1. Then an EQUAL_DISTANCE (the type 13) with its two internal d nodes (+344 and +352) gets
    /// `DCM2_equal_dimension_d_node::refresh_internal_bonds_from_help_points` (0x463300).
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE with internal d nodes: the copy of the help objects into the internal d nodes (slot 28
    /// of a help object) has no port. Also for the panics of the refresh.
    pub fn pgm_set_constraint(&mut self, v: VArg) -> bool {
        match v {
            VArg::D(DArg::Loop(h)) => {
                // `DCM2_pgm_loop_d_node::update_cache(full)` (0x828ee0): the cache status 2 of the main partition,
                // then `update_cache_for_PGM(full)`.
                let full = self.partitions[self.main].e_status != 1;
                self.update_cache_status(2);
                self.update_cache_for_pgm(h, full);
            }
            VArg::D(DArg::D(d)) => {
                let p = self.partition_of_d(d);
                let full = self.partitions[p].e_status != 1;
                self.update_d_cache(d, full);
                let internal = matches!(
                    self.d_nodes[d].equal,
                    Some(crate::system::equal_distance::EqualLink::Owner { .. })
                );
                if self.d_nodes[d].kind == ConstraintKind::EQUAL_DISTANCE && internal {
                    not_ported(
                        "refresh_internal_bonds_from_help_points of an EQUAL_DISTANCE with internal d nodes in \
                         set_constraint",
                        0x46_3300,
                    );
                }
            }
            VArg::R(r) => {
                let p = self.partition_of_r(r);
                let full = self.partitions[p].e_status != 1;
                self.update_r_cache(r, full);
            }
        }
        true
    }

    /// Slot 26 `restore_all_application_bonds()` (0x80f4d0): `DCM2_idim_sys_manager::restore_all_application_bonds`
    /// (0x817480). The result is `true`. O(n) in the d nodes.
    ///
    /// Each partition of the manager list, from its head, gets `restore_all_application_bonds_local` (0x815100) on its
    /// dimension list (+104), then on the list +136, which no function of the port makes (the local function gives 1
    /// for a null list). Each d node, from the head, with the internal status 15 and the bit 11 of +296
    /// (`pgm_redundant_bond`) gets the steps of slot 25 ([`Self::pgm_restore_application_bond`]): slot 29
    /// (`set_status(16, false)`), the bit clears, and slot 53 (`make_active`).
    pub fn pgm_restore_all_application_bonds(&mut self) -> bool {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            let k = status_slot(self.globals.apply_state.0);
            for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
                let node = &self.d_nodes[d];
                if node.s_status[k] == REMOVED_BOND_STATUS && node.flags & PGM_REDUNDANT_BOND != 0 {
                    self.pgm_restore_application_bond(d);
                }
            }
        }
        true
    }

    /// Slot 97 `undo_geometry_and_help_point_positions(mode)` (0x811240):
    /// `DCM2_idim_sys_manager::undo_geometry_and_help_point_positions(mode)` (0x81a460). The status is 0. O(n) in the
    /// nodes.
    ///
    /// Each partition of the manager list, from its head, in its apply state: for `DCM_UNDO_TO_INITIAL`,
    /// `invert_transform` (0x728b40) on the unknown, the resolved, and the unresolved list, then `undo_help_points` on
    /// the dimension list. For `DCM_UNDO_TO_PREVIOUS`, `invert_transform_last_step` (0x728ed0) on the three lists, then
    /// `undo_help_points_last_step` on the dimension list and on the system dimension list.
    pub fn pgm_undo_positions(&mut self, mode: UndoMode) {
        for p in self.partition_list.clone() {
            self.use_g2(p);
            let q = &self.partitions[p];
            let (lists, dimensions, system) =
                ([q.unknown, q.resolved, q.unresolved], q.dimensions, q.system_dimensions);
            match mode {
                UndoMode::Initial => {
                    for list in lists {
                        self.invert_transforms(list);
                    }
                    self.undo_help_points(dimensions, false);
                }
                UndoMode::Previous => {
                    for list in lists {
                        self.invert_transforms_last_step(list);
                    }
                    self.undo_help_points(dimensions, true);
                    self.undo_help_points(system, true);
                }
                // Each other mode returns 1 with no change.
                _ => return,
            }
        }
    }

    /// Slot 95 `internal_undo(mode)` (0x811130): `DCM2_idim_sys_manager::undo_evaluation(mode, false)` (0x69b740).
    /// The virtual `allowed_to_undo` of the base class is true, thus the manager calls
    /// `undo_evaluation_internal(0, null, mode, false, false)` (0x69b440, [`Self::undo_evaluation_internal`]) with no
    /// output. The timer gives no callback, and the status is 0. O(n) in the partitions and the nodes.
    pub fn pgm_internal_undo(&mut self, mode: UndoMode) {
        self.undo_evaluation_internal(mode, false);
        self.send_frustum_reads();
    }

    /// Slot 92 `apply_move_transforms(n, gs, mats, values1, values2)` (0x810fc0):
    /// `DCM2_idim_sys_manager::apply_move_transforms` (0x81a000). The result is `true`. O(n) in the nodes, plus the
    /// split children.
    ///
    /// Each node `g` of the list, in sequence: an external equal distance (slot 149) does not change. A node with a
    /// shape changer (slot 65 of the node data: only a spline or a conic has one) gets slot 64 of its data. Else the
    /// transform `DCM2_transform_2d(mats[i], E, scale1, scale2, null)` (0xb169f0) with E the relative resolution
    /// (manager globals +104) goes to [`Self::set_move_transform`]. A null array of matrices gives the identity. The
    /// two scales come from `values1` for a circle (the types 2 and 12) or an ellipse (the type 3), and from `values2`
    /// for an ellipse; each other geometry gets none.
    ///
    /// # Panics
    ///
    /// For a parametric curve with no matrix, a spline, or a conic (`apply_shape_change` and the shape changers), and
    /// for the scales of a circle or an ellipse (slots 54, 57, and 58 of the geometry).
    pub fn pgm_apply_move_transforms(
        &mut self,
        nodes: &[crate::model::arena::Id<crate::system::nodes::GNode>],
        matrices: Option<&[[[f64; 3]; 3]]>,
        values1: bool,
        values2: bool,
    ) -> bool {
        let epsilon = self.globals.resolutions.relative;
        for (i, &g) in nodes.iter().enumerate() {
            if self.is_external_equal_dist(g) {
                continue;
            }
            let kind = self.geometry(g).kind.0;
            let matrix = matrices.map(|list| list[i]);
            if matches!(kind, 5 | 6) || (kind == 4 && matrix.is_none()) {
                not_ported(
                    "apply_move_transforms of a parametric curve with no matrix, a spline, or a conic (the shape \
                     changers and apply_shape_change)",
                    0x81_a000,
                );
            }
            if (values1 && matches!(kind, 2 | 3 | 12)) || (values2 && kind == 3) {
                not_ported(
                    "apply_move_transforms with the radius values of a circle or an ellipse (the scales of the \
                     transform)",
                    0x81_a000,
                );
            }
            let mut t = crate::model::transform::Transform2d::IDENTITY;
            t.set_transform(matrix.as_ref(), f64::INFINITY, epsilon, None, None, None);
            self.set_move_transform(g, &t);
        }
        true
    }

    /// Slot 93 `check_move_transforms(n, gs, mats, values1, values2, flag, &outcome)` (0x811040):
    /// `DCM2_idim_sys_manager::check_move_transforms` (0x827fc0). The result is the outcome; the manager function gives
    /// `true`, thus the status of the slot is 0. O(n) in the nodes.
    ///
    /// Each node, in sequence, that is not null, not a regenerated parametric (`a_regenerated_parametric(false)`), and
    /// not an external equal distance (slot 149): the transform T of `mats[i]` with E (the identity for a null array),
    /// the geometry transform of the node, its inverse with E, a `DCM2_copy_geometry` of the geometry with the inverse
    /// and then T, and `DCM2_geometry::identical(geometry, copy, L, A, false)`. A line or an ellipse (the alias 3 of its
    /// offset base) also needs the same sense of the direction: `A > d · e` ends the walk. The first node that fails
    /// gives `DCM_M_AND_E_SOLVED`; with no failure the outcome is `DCM_M_AND_E_SOLVED_EXACTLY`. The same test as
    /// [`Self::solved_exactly`], with the transforms of the call.
    ///
    /// # Panics
    ///
    /// For the radius values of a circle or an ellipse (the scales of T), and for a geometry that is not a point, a
    /// line, a circle, or an ellipse (`DCM2_geometry::identical` of the other types).
    pub fn pgm_check_move_transforms(
        &mut self,
        nodes: &[Option<crate::model::arena::Id<crate::system::nodes::GNode>>],
        matrices: Option<&[[[f64; 3]; 3]]>,
        values1: bool,
        values2: bool,
    ) -> dcm_types::enums::MAndEOutcome {
        use crate::model::kinds::GeometryKind;
        use dcm_types::enums::MAndEOutcome;
        for (i, &g) in nodes.iter().enumerate() {
            let Some(g) = g else { continue };
            if self.a_regenerated_parametric(g, false) || self.is_external_equal_dist(g) {
                continue;
            }
            let kind = self.geometry(g).kind;
            if (values1 && matches!(kind.0, 2 | 3 | 12)) || (values2 && kind.0 == 3) {
                not_ported(
                    "check_move_transforms with the radius values of a circle or an ellipse (the scales of the \
                     transform)",
                    0x82_7fc0,
                );
            }
            if !matches!(kind.0, 0..=3 | 12) {
                not_ported(
                    "DCM2_geometry::identical of check_move_transforms for a geometry that is not a point, a line, a \
                     circle, or an ellipse",
                    0x82_7fc0,
                );
            }
            let p = self.partition_of(g);
            self.use_g2(p);
            let r = self.globals.resolutions;
            let mut t = crate::model::transform::Transform2d::IDENTITY;
            t.set_transform(
                matrices.map(|list| &list[i]),
                f64::INFINITY,
                r.relative,
                None,
                None,
                None,
            );
            let view = self.bond_globals().view;
            let geometry = self.bond_geometry(g);
            let inverse = geometry.transform(&view).inverse(r.relative);
            let mut copy = geometry;
            copy.copy = true;
            copy.apply_transform(&inverse, &view);
            copy.apply_transform(&t, &view);
            if !crate::construct::identical::identical(&geometry, &copy, r.linear, r.angular, false, &view) {
                return MAndEOutcome::Solved;
            }
            if matches!(kind, GeometryKind::LINE | GeometryKind::ELLIPSE) {
                let d = geometry.direction(&view);
                let e = copy.direction(&view);
                if !crate::branch::jbe(r.angular, d.dot(e)) {
                    return MAndEOutcome::Solved;
                }
            }
        }
        MAndEOutcome::SolvedExactly
    }

    /// Slot 198 `reset()` (0x8134a0): slot 13 of the manager, `reset(false, false)` (0x689710,
    /// [`Self::reset_manager`]), then `DCM2_idim_sys_manager::partition()` ([`Self::partition`]). O(n) in the
    /// partitions and the nodes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::partition`].
    pub fn pgm_reset(&mut self) {
        self.reset_manager(false, false);
        self.partition();
    }

    /// Slot 214 `unlock_dcm_solve_statuses()` (0x813880): `unlock` and `reset` of the master solve statuses (manager
    /// globals +48). O(k) in the log of the solve statuses.
    pub fn pgm_unlock_dcm_solve_statuses(&mut self) {
        self.open_master_statuses();
    }

    /// Slot 217 `lock_dcm_solve_statuses()` (0x813920): `compute_averages` (0x981360) and `lock` of the master solve
    /// statuses. O(k) in the log of the solve statuses.
    pub fn pgm_lock_dcm_solve_statuses(&mut self) {
        self.close_master_statuses();
    }

    /// Slot 215 `unlock_idim_sys_solve_statuses()` (0x8138a0): a new `DCM2_unlock_ids_list_solve_statuses` of the
    /// partition list (0x63cf20) at the interface +16: `unlock` and `reset` of the statuses of each partition of the
    /// list, from the head. A second call replaces the pointer and does not delete the old object. O(n) in the
    /// partitions.
    pub fn pgm_unlock_idim_sys_solve_statuses(&mut self) {
        let partitions = self.partition_list.clone();
        self.unlock_partition_statuses(&partitions);
        self.pgm.unlocked_statuses = true;
    }

    /// Slot 216 `lock_idim_sys_solve_statuses()` (0x8138e0): the object of slot 215, if any, goes. Its destructor
    /// (0x63cf70) walks the partition list of the time of the delete: `lock` of the statuses of each partition and
    /// `update_master_solve_statuses` into the master. O(n) in the partitions.
    pub fn pgm_lock_idim_sys_solve_statuses(&mut self) {
        if std::mem::take(&mut self.pgm.unlocked_statuses) {
            let partitions = self.partition_list.clone();
            self.lock_partition_statuses(&partitions);
        }
    }

    /// Slot 218 `set_entry_function(name)` (0x813940): `DCM2_idim_sys_manager::set_entry_function` (0x693770) copies
    /// 50 bytes of `name` (`strncpy`) to the manager +2248 and writes 0 into the byte +2297, thus the name keeps its
    /// first 49 bytes and stops at its first zero byte. Then the solve signature (+2336) and the freedom excitation
    /// signature (+2304) are cleared: only `output_signatures_and_checksums` (slot 221) and the drag output read them,
    /// and the port has no state for them. O(n) in the name.
    pub fn pgm_set_entry_function(&mut self, name: &[u8]) {
        let end = name.iter().take(49).position(|&b| b == 0).unwrap_or(name.len().min(49));
        self.pgm.entry_function = String::from_utf8_lossy(&name[..end]).into_owned();
    }

    /// The entry function name that a solve of the manager writes at its start (the 48 bytes +2248 thru +2295 and the
    /// word +2296, written inline, then the clear of the two signatures): for example `DCM2 EVALUATE` in
    /// `DCM2_idim_sys_manager::evaluate` (0x69eb90). The solves of an active PGM go to the profile manager and do not
    /// call the manager function. O(1).
    pub(crate) fn set_manager_entry_name(&mut self, name: &'static str) {
        self.pgm.entry_function = name.to_owned();
    }

    /// Slot 219 `entry_function()` (0x80e550): the text at the manager +2248. O(1).
    #[must_use]
    pub fn pgm_entry_function(&self) -> &str {
        &self.pgm.entry_function
    }

    /// Slot 220 `printf_signatures()` (0x80e560): the manager globals byte +255. The constructor of the manager
    /// globals (0x5a6ba0) writes 0 into it (the qword +248 is 0x0001000100010001), and no function of the library
    /// writes it again, thus the result is `false`. O(1).
    #[must_use]
    pub const fn pgm_printf_signatures(&self) -> bool {
        false
    }

    /// Slot 221 `output_signatures_and_checksums()` (0x813950): `DCM2_idim_sys_manager::output_signatures_and_checksums`
    /// (0x698b80) writes the signatures to the standard output only with the manager globals byte +255, which is 0
    /// (refer to [`Self::pgm_printf_signatures`]). Thus nothing changes. O(1).
    pub const fn pgm_output_signatures_and_checksums(&self) {}
}

#[cfg(test)]
mod tests {
    use crate::system::System;
    use crate::system::test_app::TestApp;

    /// `strncpy(+2248, name, 50)` and the zero byte +2297 keep 49 bytes of a long name, and a name stops at its first
    /// zero byte. A solve of the manager writes its own name.
    #[test]
    fn the_entry_function_keeps_49_bytes_of_the_name() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        assert_eq!(s.pgm_entry_function(), "");
        s.pgm_set_entry_function(&[b'a'; 60]);
        assert_eq!(s.pgm_entry_function().len(), 49);
        s.pgm_set_entry_function(b"pgm\0step");
        assert_eq!(s.pgm_entry_function(), "pgm");
        s.evaluate(dcm_types::enums::SolvingMode::StandardSolve);
        assert_eq!(s.pgm_entry_function(), "DCM2 EVALUATE");
    }
}
