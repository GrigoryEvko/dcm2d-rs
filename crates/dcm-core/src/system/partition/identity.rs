//! The identity classes of `DCM2_idimension_system::prune_identity` (0x632cd0) for the slice: the g node +144 that
//! `DCM2_find_bonds_between_rigid_supports` and the bond loader read for a circle.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The bit of +296 of a d node for an identity bond (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The bit of +296 of a d node that the identity walk reads as a separate case.
const D_FLAG_2: u32 = 2;
/// The constraint type 72 that is an identity bond also without the bit 1.
const IDENTITY_TYPE: i32 = 72;

impl<F: Application> System<F> {
    /// The class numbers of `prune_identity(main)` (0x632cd0) and `DCM2_g_node::partition_identities` (0x48d7e0)
    /// for the slice. O(n + bonds).
    ///
    /// The steps:
    ///
    /// 1. With an empty unknown list of main, the function stops.
    /// 2. `reset_identity_class` (0x724ff0) writes 0 into +144 of each node of the list. The pass for the fixed and
    ///    frozen nodes (the bool 1) runs only if the counts of the global data are more than 0, and the second reset
    ///    clears its classes. Its other effect, the prune of a cycle, is the stop of `assert_no_identity_cycle`.
    /// 3. Each node of the list, from the head, with the class 0 gets the next number from 1. `prune_identity_class`
    ///    (0x48d470) gives the same number to each node that an active identity bond connects: the type 72, or the
    ///    bit 1 of d +296. The parametric types 4 to 6 (`DCM2_partition_parametric_identities`) are not in the slice.
    /// 4. Each node of the resolved list of main gets the next number.
    ///
    /// # Panics
    ///
    /// For an active identity bond with the bit 2 of d +296: the second walk of `prune_identity_class` and
    /// `identity_unbreakable_class` (0x48ca40) are not ported (task K.3).
    pub(super) fn write_identity_classes(&mut self) {
        self.prune_identity(self.main);
    }

    /// `DCM2_idimension_system::prune_identity()` (0x632cd0) on the partition `p`, with the steps of
    /// [`Self::write_identity_classes`]. The result is the next class number after the resolved list, or 0 for an
    /// empty unknown list. `pre_process_constraints` writes it into +2508, which the slice does not read. O(n +
    /// bonds).
    ///
    /// # Panics
    ///
    /// As [`Self::write_identity_classes`].
    pub(crate) fn prune_identity(&mut self, p: Id<Partition>) -> i32 {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if nodes.is_empty() {
            return 0;
        }
        for &g in &nodes {
            self.g_nodes[g].identity_class = 0;
        }
        let mut next = 1;
        for &g in &nodes {
            if self.g_nodes[g].identity_class != 0 {
                continue;
            }
            self.fill_identity_class(g, next);
            next += 1;
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
            self.g_nodes[g].identity_class = next;
            next += 1;
        }
        next
    }

    /// The walk of `prune_identity_class(g, class, false, d)` (0x48d470): the node and each node that an active
    /// identity bond connects get the class. O(n + bonds) in the class.
    fn fill_identity_class(&mut self, start: Id<GNode>, class: i32) {
        let mut stack = vec![start];
        while let Some(g) = stack.pop() {
            if self.g_nodes[g].identity_class == class {
                continue;
            }
            self.g_nodes[g].identity_class = class;
            for h in self.active_bonds(g) {
                let d = &self.d_nodes[self.bonds[h].d_node];
                if d.kind.0 != IDENTITY_TYPE && d.flags & D_IDENTITY == 0 {
                    continue;
                }
                assert!(
                    d.flags & D_FLAG_2 == 0,
                    "an identity bond with the bit 2 of d +296 needs identity_unbreakable_class (0x48ca40): task K.3"
                );
                stack.push(self.other_node(h));
            }
        }
    }
}
