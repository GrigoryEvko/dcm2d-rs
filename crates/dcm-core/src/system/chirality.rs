//! The change of the side of a dimension: `DCM_change_chirality(ds, d, g)` (0x39aee0) and `DCM_change_chirality_ex(ds,
//! d, g1, g2)` (0x39aef0).
//!
//! The path of the original: `dimension_system::change_chirality(d, g1, g2)` (0x3b0e00) calls
//! `DCM2_idim_sys_manager::change_chirality` (0x694a20), which calls `DCM2_idimension_system::change_chirality`
//! (0x632520) on the partition of `d` (slot 224 of `d`). `DCM_change_chirality` gives null for `g2`.
//!
//! The partition function makes a `DCM2_f_node` (or a `DCM2_equal_f_node` for the type 13) in the list +208 of the
//! partition. The next solve executes it (`process_flips`, 0x81dbc0, in `process_chirality_changes`). The port stops
//! by name at the constructor of the f node: the f nodes, their test `possible` (slot 26, 0x500cd0 and 0x5013a0), and
//! their consumers come with task T.4.

use dcm_frustum::app::Application;
use dcm_types::enums::ChiralityStatus;

use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;

/// The types of `d` that the chirality of a circle `g1` permits: the bits that are clear in 0xFFFFF7FFFFFFFF3E for a
/// type of 43 or less (the types 0, 6, 7, and 43).
const CIRCLE_TYPES: u64 = !0xFFFF_F7FF_FFFF_FF3E;

/// The type of a `DCM2_equal_dimension_d_node`: EQUAL_DISTANCE.
const EQUAL_DISTANCE: i32 = 13;

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::change_chirality(d, g1, g2)` (0x694a20). A null `d` gives `DCM_CHIRALITY_UNKNOWN` with
    /// no other step. Each g node becomes its replacement in the partition of `d` (`find_replacement`, 0x688960).
    /// O(c) in the part children of each g node.
    ///
    /// # Panics
    ///
    /// For the panics of `Self::change_partition_chirality`.
    pub fn change_chirality(
        &mut self,
        d: Option<Id<DNode>>,
        g1: Option<Id<GNode>>,
        g2: Option<Id<GNode>>,
    ) -> ChiralityStatus {
        let Some(d) = d else {
            return ChiralityStatus::Unknown;
        };
        let p = self.partition_of_d(d);
        let r1 = g1.map(|g| self.find_replacement(g, p));
        let r2 = g2.map(|g| self.find_replacement(g, p));
        self.change_partition_chirality(p, d, r1, r2)
    }

    /// `find_replacement(g, p)` (0x688960): the part parent of `g` (slot 316) if it is in the partition `p`, else the
    /// first part child of that parent in `p`, else `g`. O(c) in the part children.
    fn find_replacement(&self, g: Id<GNode>, p: Id<Partition>) -> Id<GNode> {
        let parent = self.g_nodes[g].part_parent.unwrap_or(g);
        if self.partition_of(parent) == p {
            return parent;
        }
        self.g_nodes[parent]
            .part_children
            .iter()
            .copied()
            .find(|&child| self.partition_of(child) == p)
            .unwrap_or(g)
    }

    /// `DCM2_idimension_system::change_chirality(d, g1, g2)` (0x632520) on the partition `p` of `d`. O(1) plus the
    /// callbacks of the half spaces.
    ///
    /// 1. Slot 318 (`inappropriate_half_space_update`, 0x400160): the cached half spaces of the data
    ///    (`inappropriate_update_cached_half_spaces`). For a d node between two different geometries, it asks the same
    ///    half spaces as `update_cached_half_spaces` (0x3850e0): refer to `Self::read_half_spaces`.
    /// 2. Slot 317 (`update_roots_from_half_space`, 0x3fe890): `DCM2_dynamic_root_update` if a half space is not 0.
    /// 3. A half space that is not 0 gives `DCM_CHIRALITY_NO_CHANGE`.
    /// 4. With `g2`: only a `DCM2_equal_dimension_d_node` (slot 228) with a valid pair of `g1` and `g2` continues.
    ///    With `g1` only: `g1` must be a circle and the type of `d` 0, 6, 7, or 43. With no g node: the type of `d`
    ///    must be 0 or 43. Each other case gives `DCM_CHIRALITY_NO_CHANGE`.
    /// 5. The f node of the change (refer to the module documentation).
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE d node (slot 228, `pair_number` and `valid_pair` of `DCM2_equal_dimension_d_node`, task
    /// T.4), and at step 5 (task T.4). For the panics of `Self::d_dynamic_root_update`.
    fn change_partition_chirality(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        g1: Option<Id<GNode>>,
        g2: Option<Id<GNode>>,
    ) -> ChiralityStatus {
        self.read_half_spaces(d, self.d_nodes[d].app);
        if self.d_nodes[d].data.half_spaces != [0, 0] {
            self.d_dynamic_root_update(d);
        }
        let kind = self.d_nodes[d].kind.0;
        assert!(
            kind != EQUAL_DISTANCE,
            "the equal dimension d node (slot 228, pair_number and valid_pair) of \
             DCM2_idimension_system::change_chirality (0x632520) comes with task T.4"
        );
        if self.d_nodes[d].data.half_spaces != [0, 0] {
            return ChiralityStatus::NoChange;
        }
        let permitted = match (g1, g2) {
            // Only an equal dimension d node has a valid pair (slot 228 of a `DCM2_d_node` gives null).
            (_, Some(_)) => false,
            (Some(g1), None) => {
                self.geometry(g1).kind == GeometryKind::CIRCLE
                    && u32::try_from(kind).is_ok_and(|t| t <= 43 && CIRCLE_TYPES >> t & 1 != 0)
            }
            (None, None) => matches!(kind, 0 | 43),
        };
        if !permitted {
            return ChiralityStatus::NoChange;
        }
        panic!(
            "the f node of DCM2_idimension_system::change_chirality (0x632520) for the d node of the type {kind} in the \
             partition with the e_status {} (DCM2_f_node, 0x500df0, its test possible, 0x500cd0, and process_flips, \
             0x81dbc0) comes with task T.4",
            self.partitions[p].e_status
        )
    }
}
