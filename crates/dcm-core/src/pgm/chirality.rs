//! `DCM2_idimension_system::set_bond_chiralities(current)` (0x822620): the root numbers of the d nodes and the g
//! nodes of a partition from the present or the initial positions, which the internal evaluate of the PGM (slot 70)
//! calls without the help point argument.
//!
//! # The original
//!
//! The function asks the profile manager (the slots 19, 20, 5, and 18, and in its steps the slots 5, 15, and 16) and
//! sets the root numbers with `set_d_root_numbers(list, type)` (0x81e000) and `set_g_root_numbers(list, type)`
//! (0x81e3c0). The `DCM2_root_setting_type` selects the nodes: 0 only the nodes of the PGM (`is_pgm_d_node`, 0x8156e0,
//! and `to_be_computed_from_pgm_bond`, 0x8158e0), 1 only the other nodes, and 2 all nodes. The type 1 runs with the
//! geometries and the help objects in the initial positions of the positions caches (the module `pgm::place`).
//!
//! The result is `false` unless slot 18 of the profile manager answers `true` (and, in the step of the current
//! positions, slot 16). The mock of the oracle answers 0 to the slots 15, 16, 18, and 19, thus the internal evaluate
//! stops with `clean_up_abort` after the function, and only its changes of the roots and the chirality flags stay.

use dcm_frustum::app::Application;

use super::not_ported;
use super::place::Place;
use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::model::view::ApplyState;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The type bits of the nodes that are not geometries (0xA703800).
const NOT_GEOMETRY: u32 = 0x0A70_3800;

/// Bit 11 of the flag word +296 of a d node: `DCM2_d_node::pgm_redundant_bond` (0x40b260) reads it.
const PGM_REDUNDANT_BOND: u32 = 0x800;

/// The bit 0x20 of the flag word of the dimension data (+120): `is_pgm_d_node` (0x8156e0) counts such a d node as a
/// node of the PGM.
const DATA_PGM: u32 = 0x20;

/// The sign bit of the byte +489 of a g node (the bit 0x8000 of the flag word +488): `set_g_root_numbers` passes such
/// a node.
const PRE_RESOLVED: u32 = 0x8000;

/// The `DCM2_root_setting_type` of the root numbers: which nodes the two walks set.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum RootSetting {
    /// 0: only the nodes of the PGM
    Pgm,
    /// 1: only the nodes that are not nodes of the PGM
    NotPgm,
    /// 2: all nodes
    All,
}

impl RootSetting {
    /// Return `true` if the walk sets a node, with `pgm` the test of the node of the PGM. O(1).
    const fn selects(self, pgm: bool) -> bool {
        match self {
            Self::Pgm => pgm,
            Self::NotPgm => !pgm,
            Self::All => true,
        }
    }
}

/// `CSWTCH_1157` (0xba3188) for the apply states 2 thru 13, and the states 7 thru 9: `set_bond_chiralities` returns
/// `true` with no change in the states 2, 5, 6, 7, 8, 9, 12, and 13. O(1).
const fn skips_state(state: i32) -> bool {
    matches!(state, 2 | 5 | 6 | 7 | 8 | 9 | 12 | 13)
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::set_bond_chiralities(current)` (0x822620) of the partition `p`. O(n) in the nodes,
    /// plus the root measures and the regenerates.
    ///
    /// 1. With the manager globals byte +24 ([`super::Pgm::internal_evaluate`]), the result is `true` with no change.
    ///    Also in the apply states 2, 5, 6, 7, 8, 9, 12, and 13 of the partition ([`skips_state`]).
    /// 2. `passify_transient_bonds` on the resolved list.
    /// 3. Slot 19 of the profile manager. With the answer 6 and the answer 1 of slot 20,
    ///    [`Self::set_bond_chiralities_to_initial_positions`] with the type 2. Else with `current`,
    ///    [`Self::set_bond_chiralities_to_current_positions`] with the type 2. Else the initial positions with the type
    ///    1, then the current positions with the type 0. The result is that of the step.
    /// 4. `reset_chirality` of the partition ([`Self::reset_partition_chirality`]), `process_chirality_changes`, and
    ///    `DCM2_process_equal_distance_half_spaces` on the resolved list ([`Self::process_equal_distance_half_spaces`]).
    ///    A failure of `process_chirality_changes` gives the result `false`.
    /// 5. The result is `false` unless slot 5 and slot 18 of the profile manager answer `true`.
    /// 6. `activate_transient_bonds` on the resolved list.
    ///
    /// # Panics
    ///
    /// With no profile manager (the original reads it with no test), and for the stops of the steps.
    pub(crate) fn set_bond_chiralities(&mut self, p: Id<Partition>, current: bool) -> bool {
        if self.pgm.internal_evaluate || skips_state(self.globals.apply_state.0) {
            return true;
        }
        let resolved = self.partitions[p].resolved;
        self.passify_transient_bonds_of_list(resolved);
        let manager = self
            .pgm
            .shared_manager()
            .expect("set_bond_chiralities (0x822620) reads the profile manager with no test");
        let mut ok = if manager.query(19) == 6 && manager.iteration_query() == 1 {
            self.set_bond_chiralities_to_initial_positions(p, RootSetting::All)
        } else if current {
            self.set_bond_chiralities_to_current_positions(p, RootSetting::All)
        } else {
            let initial = self.set_bond_chiralities_to_initial_positions(p, RootSetting::NotPgm);
            let current = self.set_bond_chiralities_to_current_positions(p, RootSetting::Pgm);
            initial && current
        };
        self.reset_partition_chirality(p);
        if !self.process_chirality_changes(p) {
            ok = false;
        }
        self.process_equal_distance_half_spaces(resolved);
        if !(manager.is_active() && manager.query(18) & 0xff != 0) {
            ok = false;
        }
        self.activate_transient_bonds_of_list(resolved);
        ok
    }

    /// `set_bond_chiralities_to_initial_positions(type)` (0x822540) of the partition `p`: the help objects and the
    /// geometries go into their initial positions ([`Self::place_help_points`] and [`Self::place_geometries`]), the
    /// root numbers of the dimension list, the system dimension list, and the resolved list follow, and the objects go
    /// back into their current positions. The result is `true`: each step of the port returns 1. O(n) in the nodes,
    /// plus the root measures and the regenerates.
    fn set_bond_chiralities_to_initial_positions(&mut self, p: Id<Partition>, setting: RootSetting) -> bool {
        self.place_help_points(p, Place::Initial);
        self.place_geometries(p, Place::Initial);
        let q = &self.partitions[p];
        let (dimensions, system, resolved) = (q.dimensions, q.system_dimensions, q.resolved);
        self.set_d_root_numbers_of(p, dimensions, setting);
        self.set_d_root_numbers_of(p, system, setting);
        self.set_g_root_numbers_of(resolved, setting);
        self.place_help_points(p, Place::Current);
        self.place_geometries(p, Place::Current);
        true
    }

    /// `set_bond_chiralities_to_current_positions(type)` (0x81e5d0) of the partition `p`. O(n) in the nodes, plus the
    /// root measures.
    ///
    /// With slot 5 of the profile manager, the answer of slot 15 is v. Then the root numbers of the dimension list,
    /// the list +136 (null in the port), the system dimension list, and the resolved list. The result is v if slot 5
    /// and slot 16 of the profile manager answer `true` at the end, else `false`.
    fn set_bond_chiralities_to_current_positions(&mut self, p: Id<Partition>, setting: RootSetting) -> bool {
        let manager = self.pgm.shared_manager();
        let answer = manager
            .as_ref()
            .is_some_and(|m| m.is_active() && m.query(15) & 0xff != 0);
        let q = &self.partitions[p];
        let (dimensions, system, resolved) = (q.dimensions, q.system_dimensions, q.resolved);
        self.set_d_root_numbers_of(p, dimensions, setting);
        self.set_d_root_numbers_of(p, system, setting);
        self.set_g_root_numbers_of(resolved, setting);
        manager.is_some_and(|m| m.is_active() && m.query(16) & 0xff != 0) && answer
    }

    /// `DCM2_idimension_system::set_d_root_numbers(list, type)` (0x81e000) on the d list `list` of the partition `p`,
    /// from the head. O(n) in the d nodes, plus the root measures.
    ///
    /// Each d node with dimension data (slot 320, each d node of the port) gets the test of the PGM
    /// ([`Self::is_pgm_d_node`]) for each type. A node of the setting gets the steps of `set_all_bond_roots`: the
    /// root number of a DISTANCE between two points of a numerical subdiagram, else slot 60 (`set_root_number(1)`),
    /// and `set_circle_root` with no bit 0x40 in the flag word of the data.
    fn set_d_root_numbers_of(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>, setting: RootSetting) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let pgm = self.is_pgm_d_node(d);
            if setting.selects(pgm) {
                self.set_d_root_number_step(p, d);
            }
        }
    }

    /// `DCM2_idimension_system::set_g_root_numbers(list, type)` (0x81e3c0) on the g list `list`, from the head. O(n)
    /// in the g nodes, plus the root measures.
    ///
    /// A node acts only if it is a geometry or a resolved set (slot 120), its fixed state (+140) is not 0, its status
    /// is 11, 12, or 13, its computing object type ([`Self::computing_object_type`]) is not 1 thru 4, 8, or 9, and it
    /// has no sign bit in the byte +489. It is a node of the PGM if `to_be_computed_from_pgm_bond`
    /// ([`Self::to_be_computed_from_pgm_bond`]) is `true` and `identical_to_pgm_geometry` is `true` for the node, or
    /// for a resolved set for the g node of one of its supports (the array +528). A node of the setting gets
    /// `calculate_roots(null, 4, 0, false)` if its root number is not −1, then its computing object (+304) gets the
    /// same if its root number is not −1.
    fn set_g_root_numbers_of(&mut self, list: Id<NodeList<GNode>>, setting: RootSetting) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let node = &self.g_nodes[g];
            let resolved_set = node.set.is_some();
            if (self.geometry(g).type_bit & NOT_GEOMETRY != 0 && !resolved_set)
                || node.fixed.0 == 0
                || !(11..=13).contains(&self.s_status(g))
            {
                continue;
            }
            let kind = self.computing_object_type(g);
            if matches!(kind, 1..=4 | 8 | 9) || self.g_nodes[g].flags & PRE_RESOLVED != 0 {
                continue;
            }
            let pgm = self.to_be_computed_from_pgm_bond(g)
                && match self.g_nodes[g].set.as_deref() {
                    Some(set) => set
                        .supports
                        .iter()
                        .any(|&h| self.identical_to_pgm_geometry(self.bonds[h].g_node)),
                    None => self.identical_to_pgm_geometry(g),
                };
            if !setting.selects(pgm) {
                continue;
            }
            if self.g_nodes[g].root_number != -1 {
                self.calculate_roots_in_state_0(g);
            }
            if let Some(c) = self.g_nodes[g].computing_object
                && self.g_nodes[c].root_number != -1
            {
                self.calculate_roots_in_state_0(c);
            }
        }
    }

    /// `DCM2_g_node::calculate_roots(null, 4, 0, false)` (0x902f60) of `g`: the view model mode 4 runs in the apply
    /// state 0 of its `DCM2_apply_transforms`, as in [`Self::pgm_set_bond_root`]. O(1), plus the root measures.
    fn calculate_roots_in_state_0(&mut self, g: Id<GNode>) {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let _ = self.calculate_roots(g, 0);
        self.globals.apply_state = saved;
    }

    /// `DCM2_g_node::computing_object_type()` (slot 58): the class code of a computing object. The base function
    /// (0x5e5380) gives slot 58 of the computing object (+304), or 0 with none. The classes of the port: a scalable
    /// node 1 (0x361120), an affine node 2 (0x361170), a numerical node 3 (0x361190), a part sub node 4 (0x361200), a
    /// resolved set 5 (0x9136c0), a symmetric pair 6 (0xae4d50), a ladder set 7 (0xae7ee0), a chain 10 (0x2d9f20),
    /// and an equally local pair 11 (0x47f6a0). O(d) in the depth of the computing objects.
    fn computing_object_type(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        if node.scalable.is_some() {
            1
        } else if node.affine.is_some() {
            2
        } else if node.subdiagram.is_some() {
            3
        } else if node.part_od.is_some() {
            4
        } else if node.set.is_some() {
            5
        } else if node.symmetric_pair.is_some() {
            6
        } else if node.ladder_set.is_some() {
            7
        } else if node.chain.is_some() {
            10
        } else if node.equally_local_pair.is_some() {
            11
        } else {
            node.computing_object.map_or(0, |c| self.computing_object_type(c))
        }
    }

    /// `is_pgm_d_node(d)` (0x8156e0): `true` for a d node of the PGM. O(k·b) in the identicals of the ends and their
    /// bonds.
    ///
    /// 1. The bit 0x20 of the flag word of the data, or `pgm_redundant_bond` (bit 11 of +296), gives `true`.
    /// 2. A d node with an application pointer (the data +24) tests its ends with
    ///    `identical_to_pgm_offset_geometry` (0x815590). With no identical geometry with a PGM frustum pointer the
    ///    result is `false`.
    /// 3. Else the g node of each bond and the nodes of the slots 175 thru 177 (null in the base class) must be
    ///    identical to a geometry with a PGM frustum pointer (`identical_to_pgm_geometry`), else the result is
    ///    `false`. Then a DISTANCE (the type 0) gives `an_internal_equal_distance`, the type 1 `false`, and each other
    ///    type `true`.
    ///
    /// # Panics
    ///
    /// For a d node with an application pointer whose first end has an identical with a PGM frustum pointer: slot 59
    /// of the profile manager has no answer in the mock, thus the original stops there. Also for a d node class that
    /// overrides the slots 175 thru 177.
    fn is_pgm_d_node(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.data.flags & DATA_PGM != 0 || node.flags & PGM_REDUNDANT_BOND != 0 {
            return true;
        }
        let [g1, g2] = self.d_ends(d);
        if node.data.has_app {
            if self.identical_to_pgm_geometry(g1) {
                not_ported(
                    "identical_to_pgm_offset_geometry of a d node with an application pointer on a geometry of the PGM \
                     (slot 59 of the profile manager)",
                    0x81_5590,
                );
            }
            return false;
        }
        if !self.identical_to_pgm_geometry(g1) || !self.identical_to_pgm_geometry(g2) {
            return false;
        }
        // The slots 175 thru 177 of the original are the slots 174 thru 176 of the override tables.
        for slot in [174, 175, 176] {
            self.stop_at_override(d, slot);
        }
        match node.kind.0 {
            0 => self.an_internal_equal_distance(d),
            1 => false,
            _ => true,
        }
    }

    /// `to_be_computed_from_pgm_bond(g)` (0x8158e0): `true` if the d node of the last bond that the walk tests is a
    /// node of the PGM ([`Self::is_pgm_d_node`]). O(b) in the bonds of `g`, its members, and its supports.
    ///
    /// The stack gets the active bonds of `g` (`store_all_active(stack, null)`), then of each member of its member
    /// list (slot 26), then for a resolved set (slot 120) the active bonds of the g node of each support (the array
    /// +528, from the index 0) and the support itself, which gets a `DCM2_flag`. The walk reads the stack from the
    /// index 0, thus from the top: a bond that is active (+52 is not 1) or has the flag, and whose pair is passive,
    /// gets the test. A test with the result `false` ends the walk. With no tested bond the result is `false`.
    fn to_be_computed_from_pgm_bond(&self, g: Id<GNode>) -> bool {
        let mut stack: Vec<Id<Bond>> = Vec::new();
        self.store_active_bonds(g, None, &mut stack);
        if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
            for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                self.store_active_bonds(m, None, &mut stack);
            }
        }
        let mut flagged = Vec::new();
        if let Some(set) = self.g_nodes[g].set.as_deref() {
            for &h in &set.supports {
                self.store_active_bonds(self.bonds[h].g_node, None, &mut stack);
                stack.push(h);
                flagged.push(h);
            }
        }
        let mut result = false;
        for &h in stack.iter().rev() {
            let bond = &self.bonds[h];
            let pair_passive = bond.pair.is_some_and(|q| self.bonds[q].passive);
            if (!bond.passive || flagged.contains(&h)) && pair_passive {
                result = self.is_pgm_d_node(bond.d_node);
                if !result {
                    break;
                }
            }
        }
        result
    }

    /// `DCM2_idimension_system::reset_chirality()` (0x6380e0) of the partition `p`: `DCM2_d_node::reset_chirality`
    /// (0x405e60) of each d node of the system dimension list (+144), the dimension list (+104), and the
    /// auto-dimension list (+2912), from the head. O(n) in the d nodes.
    fn reset_partition_chirality(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.system_dimensions, q.dimensions, q.auto_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.reset_chirality(d);
            }
        }
    }

    /// `DCM2_process_equal_distance_half_spaces(list)` (0x465020) on the g list `list`: slot 270 (`equal_dist`) of
    /// each node, from the head. A node with no equal distance does not act. O(n) in the nodes.
    ///
    /// # Panics
    ///
    /// For an equal distance: `DCM2_equal_scalar::definite_solved_value` (0x4839a0) and the half spaces of its hes
    /// nodes (slot 93 of each d node) have no port.
    fn process_equal_distance_half_spaces(&self, list: Id<NodeList<GNode>>) {
        if nodes_of(&self.g_nodes, &self.g_lists, list)
            .into_iter()
            .any(|g| self.is_equal_dist(g))
        {
            not_ported(
                "DCM2_process_equal_distance_half_spaces of an equal distance (definite_solved_value and the half \
                 spaces of its hes nodes)",
                0x46_5020,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_of_the_states_has_the_bytes_of_the_original() {
        // `CSWTCH_1157` (0xba3188): 01 00 00 01 01 00 00 00 00 00 01 01 for the states 2 thru 13, and the states 7
        // thru 9 return before the walk.
        let table = [1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1];
        for (i, &byte) in table.iter().enumerate() {
            let state = i32::try_from(i).unwrap() + 2;
            assert_eq!(
                skips_state(state),
                byte == 1 || (7..=9).contains(&state),
                "state {state}"
            );
        }
        assert!(!skips_state(0) && !skips_state(1) && !skips_state(14));
    }

    #[test]
    fn the_setting_selects_the_nodes_of_its_type() {
        assert!(RootSetting::Pgm.selects(true) && !RootSetting::Pgm.selects(false));
        assert!(!RootSetting::NotPgm.selects(true) && RootSetting::NotPgm.selects(false));
        assert!(RootSetting::All.selects(true) && RootSetting::All.selects(false));
    }
}
