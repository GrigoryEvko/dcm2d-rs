//! The C pointers of the nodes: one stable address for each live g node, d node, r node, e node, variable, and p node
//! of a system.
//!
//! The original gives the address of its internal node object as the public `g_node *`, `d_node *`, or `r_node *`
//! (refer to [`dcm_types::handles`]). The application cannot read a node, but it compares node pointers with each
//! other and with its own pointers. The callback `DCM_erased_node` gives the same pointer that the add function
//! returned. Thus each live node gets the address of a small allocation of its own:
//!
//! - The address is not null, and no other live object of the process has it.
//! - The address stays the same until the erase of the node.
//! - After the erase, the allocator can give the address to a new node, as the original does.
//!
//! The core gives the node of `erased_node` as an [`AnyNode`]: the arena index without the generation. One arena
//! slot holds one live node at a time, thus the [`AnyNode`] finds the pointer.

use core::ffi::c_void;
use std::collections::HashMap;

use dcm_core::model::arena::Id;
use dcm_core::system::delete::{d_handle, e_handle, g_handle, p_handle, r_handle, v_handle};
use dcm_core::system::e_node::ENode;
use dcm_core::system::nodes::{DNode, GNode, RNode};
use dcm_core::system::p_node::PNode;
use dcm_types::handles::AnyNode;

/// A node of the core that has a C pointer: a g node, a d node, an r node, an e node, a variable, or a p node.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum NodeId {
    /// A geometry node from `DCM_add_g`
    G(Id<GNode>),
    /// A dimension node from `DCM_add_d`
    D(Id<DNode>),
    /// A dimension node on one geometry from `DCM_add_r`
    R(Id<RNode>),
    /// An equation node from `DCM_add_e`
    E(Id<ENode>),
    /// A variable from `DCM_add_v`, `DCM_add_vd`, or `DCM_add_vr`: a g node of the core with the public type v node
    V(Id<GNode>),
    /// A p node from `DCM_parameter_node` or `DCM_parameter_node_at_end`
    P(Id<PNode>),
}

impl NodeId {
    /// Return the public handle that the core gives to `erased_node` for this node. O(1).
    fn handle(self) -> AnyNode {
        match self {
            Self::G(g) => g_handle(g),
            Self::D(d) => d_handle(d),
            Self::R(r) => r_handle(r),
            Self::E(e) => e_handle(e),
            Self::V(v) => v_handle(v),
            Self::P(p) => p_handle(p),
        }
    }
}

/// The memory behind the C pointer of one node: the address of the `dimension_system` object of the node. The
/// application does not read it. A backdoor that takes only a node pointer reads it to find the system, as the original
/// finds the manager through the node (slot 28 of the node, then +2696).
#[derive(Debug)]
#[repr(C)]
pub struct Anchor {
    /// The address of the `dimension_system` object of the node, or 0 for a table with no system
    system: usize,
}

impl Anchor {
    /// Return the address of the `dimension_system` object of the node with the C pointer `pointer`.
    ///
    /// # Safety
    ///
    /// `pointer` must be the C pointer of a live node of this library: the address of its anchor.
    #[must_use]
    pub const unsafe fn system_of(pointer: *const c_void) -> usize {
        // SAFETY: the caller guarantees the address of a live anchor, which is `repr(C)` with the address first.
        unsafe { (*pointer.cast::<Self>()).system }
    }

    /// Return the C pointer that this anchor gives to its node.
    pub fn pointer(self: &mut Box<Self>) -> *mut c_void {
        (&raw mut **self).cast()
    }
}

/// The node and the anchor of one live C pointer.
#[derive(Debug)]
struct Entry {
    /// The node of the core
    id: NodeId,
    /// The allocation whose address is the C pointer
    anchor: Box<Anchor>,
}

/// The C pointers of the live nodes of one system.
#[derive(Debug, Default)]
pub struct Handles {
    /// The node of each live C pointer, by address
    by_address: HashMap<usize, NodeId>,
    /// The entry of each live node, by its public handle
    by_handle: HashMap<AnyNode, Entry>,
    /// The address of the `dimension_system` object, which each new anchor keeps
    system: usize,
}

impl Handles {
    /// Set the address of the `dimension_system` object of the nodes. The constructor of the system calls it before
    /// the first node.
    pub const fn set_system(&mut self, system: usize) {
        self.system = system;
    }

    /// Return the C pointer of a node. The first call for a node makes its pointer. O(1) amortized.
    ///
    /// If the slot of the node held a different node that has no `erased_node` callback, that node loses its pointer.
    pub fn pointer(&mut self, id: NodeId) -> *mut c_void {
        let handle = id.handle();
        if let Some(entry) = self.by_handle.get_mut(&handle)
            && entry.id == id
        {
            return entry.anchor.pointer();
        }
        if let Some(mut stale) = self.by_handle.remove(&handle) {
            self.by_address.remove(&stale.anchor.pointer().addr());
        }
        let mut anchor = Box::new(Anchor { system: self.system });
        let pointer = anchor.pointer();
        self.by_address.insert(pointer.addr(), id);
        self.by_handle.insert(handle, Entry { id, anchor });
        pointer
    }

    /// Return the node of a C pointer, or `None` if no live node of this system has the pointer. O(1).
    #[must_use]
    pub fn find(&self, pointer: *const c_void) -> Option<NodeId> {
        self.by_address.get(&pointer.addr()).copied()
    }

    /// Return the C pointer of the live node with the public handle `handle` as an address, or `None` if the node has
    /// no pointer. O(1).
    #[must_use]
    pub fn address(&self, handle: AnyNode) -> Option<usize> {
        self.by_handle
            .get(&handle)
            .map(|entry| (&raw const *entry.anchor).addr())
    }

    /// Remove the pointer of an erased node, and return its anchor. The address of the anchor is the C pointer of
    /// the node. Drop the anchor after the `erased_node` callback. O(1).
    pub fn take(&mut self, handle: AnyNode) -> Option<Box<Anchor>> {
        let mut entry = self.by_handle.remove(&handle)?;
        self.by_address.remove(&entry.anchor.pointer().addr());
        Some(entry.anchor)
    }
}

#[cfg(test)]
mod tests {
    use dcm_core::model::arena::Arena;

    use super::*;

    /// Return the three nodes of the first slot of each arena: a g node, a d node, and an r node.
    fn first_nodes() -> [NodeId; 3] {
        [
            NodeId::G(Arena::<GNode>::new().next_id()),
            NodeId::D(Arena::<DNode>::new().next_id()),
            NodeId::R(Arena::<RNode>::new().next_id()),
        ]
    }

    #[test]
    fn each_kind_gets_its_own_pointer_until_the_erase() {
        let nodes = first_nodes();
        let mut handles = Handles::default();
        let pointers = nodes.map(|node| handles.pointer(node));
        assert!(pointers.iter().all(|p| !p.is_null()));
        assert_ne!(pointers[0], pointers[1]);
        assert_ne!(pointers[1], pointers[2]);
        assert_ne!(pointers[0], pointers[2]);
        assert_eq!(handles.pointer(nodes[0]), pointers[0]);
        assert_eq!(nodes.map(|node| handles.pointer(node)), pointers);
        assert_eq!(handles.find(pointers[1]), Some(nodes[1]));
        let erased = handles.take(nodes[1].handle()).map(|mut anchor| anchor.pointer());
        assert_eq!(erased, Some(pointers[1]));
        assert_eq!(handles.find(pointers[1]), None);
        assert_eq!(handles.find(pointers[2]), Some(nodes[2]));
        assert!(handles.take(nodes[1].handle()).is_none());
        assert_eq!(handles.find(core::ptr::null()), None);
    }

    #[test]
    fn a_g_node_and_a_variable_of_one_slot_get_two_pointers() {
        let slot = Arena::<GNode>::new().next_id();
        let e = Arena::<ENode>::new().next_id();
        let mut handles = Handles::default();
        let g = handles.pointer(NodeId::G(slot));
        let v = handles.pointer(NodeId::V(slot));
        let equation = handles.pointer(NodeId::E(e));
        assert_ne!(g, v);
        assert_eq!(handles.find(v), Some(NodeId::V(slot)));
        assert_eq!(handles.find(equation), Some(NodeId::E(e)));
        assert!(handles.take(NodeId::V(slot).handle()).is_some());
        assert_eq!(handles.find(g), Some(NodeId::G(slot)));
    }
}
