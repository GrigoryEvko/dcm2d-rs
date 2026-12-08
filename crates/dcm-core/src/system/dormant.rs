//! The dormant state of a node: the backdoor `DCM2_set_dormant_state(type, node, on)` (0x2b1740) (task C.1fm).
//!
//! A dormant g node is in the dormant list of its partition (`DCM2_idimension_system` +96) and not in its unknown
//! list (+56). `DCM2_g_node::make_dormant` (0x5fb130) and `make_non_dormant` (0x5fb2a0) only move the node between the
//! two lists with slot 20 (`move_to_list` with no position). A dormant node is not in the walks of the g lists of a
//! solve, but `DCM2_idimension_system::empty` (0x63c270), `erase_all` (0x630fb0), and the list functions of the
//! partition (`list_g_nodes`, 0x277c60) read the dormant list.
//!
//! The port has the dormant state only for an isolated g node (refer to `System::isolated`): a node with a bond, a
//! radius bond, or an application link stays reachable through the bonds of its d nodes in the original, and the
//! d nodes then point to a g node in no walk of the partition. The port stops with a named panic in that case, and when
//! a dormant node gets a bond or a term. `move_nodes` (0x63c0d0) does not move the dormant list, thus `safe_delete`
//! of a partition with a dormant node erases the node: the destructor of the partition runs `erase_all`.
//!
//! For a d node, an r node, or an e node, the state 0 changes nothing (the node is not dormant), and the state 1 calls
//! `make_dormant` (slot 136), whose `DCM2_g_node::verify_dormant_data` (0x42a580) gives null in 78.3.0: the original
//! then reads null in `verify_h_list` and stops.

use dcm_frustum::app::Application;

use super::System;
use super::delete::{d_handle, e_handle, g_handle, r_handle, v_handle};
use super::nodes::GNode;
use super::queries::Walked;
use crate::journal;
use crate::model::arena::Id;
use crate::model::list::{NodeList, move_to_list};

/// The task of the paths of the dormant state with no port.
const TASK: &str = "task C.1fm";

impl<F: Application> System<F> {
    /// Return the dormant list (+96) of the partition `p`. The port makes the list at its first use, and the list
    /// belongs to the partition. O(1).
    fn dormant_list(&mut self, p: Id<super::Partition>) -> Id<NodeList<GNode>> {
        if let Some(list) = self.partitions[p].dormant {
            return list;
        }
        let list = self.g_lists.insert(NodeList::new());
        self.owner.insert(list, p);
        self.partitions[p].dormant = Some(list);
        list
    }

    /// `true` if the g node is in the dormant list of its partition. O(1).
    #[must_use]
    pub fn is_dormant(&self, g: Id<GNode>) -> bool {
        let list = self.g_nodes[g].links.list_field();
        list.is_some() && list == self.owner_dormant(g)
    }

    /// The dormant list of the partition of the list of `g`, or `None`.
    fn owner_dormant(&self, g: Id<GNode>) -> Option<Id<NodeList<GNode>>> {
        let list = self.g_nodes[g].links.list_field()?;
        let p = self.owner.get(&list)?;
        self.partitions[*p].dormant
    }

    /// Stop with a named panic if `g` is dormant: the caller gives it a bond, which the port does not have for a
    /// dormant node.
    ///
    /// # Panics
    ///
    /// If `g` is dormant.
    pub(crate) fn assert_not_dormant(&self, g: Id<GNode>, site: &str) {
        assert!(
            !self.is_dormant(g),
            "{site}: a bond of a dormant g node (DCM2_set_dormant_state, 0x2b1740) has no port ({TASK})"
        );
    }

    /// `DCM2_g_node::make_dormant` (0x5fb130): a node that is not in the dormant list of its partition goes there.
    ///
    /// # Panics
    ///
    /// For a member of a set (the dormant list of the set, `verify_dormant_glist` 0x95ef60) and for a node that is not
    /// isolated (refer to the module documentation).
    fn make_dormant(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g]
            .links
            .list_field()
            .expect("an application g node is in a list");
        assert!(
            !self.set_lists.contains_key(&list),
            "DCM2_g_node::make_dormant (0x5fb130) of a member of a set: the dormant list of a set has no port ({TASK})"
        );
        let p = self.partition_of(g);
        let dormant = self.dormant_list(p);
        if list == dormant {
            return;
        }
        assert!(
            self.isolated(g) && self.g_nodes[g].part_children.is_empty(),
            "DCM2_g_node::make_dormant (0x5fb130) of a g node with relations: the walks of its d nodes to a dormant \
             node have no port ({TASK})"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(dormant), None);
    }

    /// `DCM2_g_node::make_non_dormant` (0x5fb2a0): a node of the dormant list goes to the unknown list (+56) of its
    /// partition.
    ///
    /// # Panics
    ///
    /// For a member of a set.
    fn make_non_dormant(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g]
            .links
            .list_field()
            .expect("an application g node is in a list");
        assert!(
            !self.set_lists.contains_key(&list),
            "DCM2_g_node::make_non_dormant (0x5fb2a0) of a member of a set: the dormant list of a set has no port \
             ({TASK})"
        );
        if !self.is_dormant(g) {
            return;
        }
        let unknown = self.partitions[self.partition_of(g)].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
    }

    /// `DCM2_set_dormant_state(type, node, on)` (0x2b1740) of a node that is not null: the journal line `type node on`
    /// (the type as its `DCM_node_type` text), the work, `DCM2_idim_sys_manager::reset(0, 0)` (slot 13, refer to
    /// [`Self::reset_manager`]), and the same journal line. The work: `make_dormant` with `on` not 0, else
    /// `make_non_dormant`. `node_type` is the `DCM_node_type` of the call: 0 for a g node or a variable, 1, 2, 3 for a
    /// d, r, or e node.
    ///
    /// # Panics
    ///
    /// For a d node, an r node, or an e node with `on` not 0: the original stops (refer to the module documentation).
    /// Also for the paths of `make_dormant` with no port: a member of a set, and a node that is not isolated.
    pub fn set_dormant_state(&mut self, node_type: i32, node: Walked, on: i32) {
        let handle = match node {
            Walked::G(g) => g_handle(g),
            Walked::V(v) => v_handle(v),
            Walked::D(d) => d_handle(d),
            Walked::R(r) => r_handle(r),
            Walked::E(e) => e_handle(e),
            Walked::P(p) => super::delete::p_handle(p),
        };
        let pointer = self.app.journal_node_pointer(handle);
        let text = super::backdoors::enum_text(super::backdoors::EnumKind::NodeType, node_type)
            .and_then(|text| text.to_str().ok());
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(text, node_type).pointer(pointer).int(on);
        };
        let work = |s: &mut Self| {
            match node {
                Walked::G(g) | Walked::V(g) if on != 0 => s.make_dormant(g),
                Walked::G(g) | Walked::V(g) => s.make_non_dormant(g),
                _ => assert!(
                    on == 0,
                    "DCM2_set_dormant_state (0x2b1740) of a d, r, or e node: verify_dormant_data (0x42a580) gives null, \
                     and the original reads it ({TASK})"
                ),
            }
            s.reset_manager(false, false);
        };
        journal::backdoor(self, "DCM2_set_dormant_state", write, work, |l, ()| write(l));
    }
}
