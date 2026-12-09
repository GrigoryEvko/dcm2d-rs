//! Typed identifiers for the nodes of one dimension system.
//!
//! The Rust interface gives a typed index into the arena of the dimension system. An index
//! starts at 1, thus `Option<handle>` has the size of the index.
//!
//! # The node model of the original library
//!
//! These facts come from the Linux build 78.3.0. They limit the design of the C interface.
//!
//! - A public `g_node *` is the address of the internal `DCM2_g_node` object. The wrappers do
//!   not adjust or convert it. For example, `dimension_system::add_d` at 0x39f400 gives the two
//!   pointers without a change to `DCM2_idim_sys_manager::add_d` at 0x68e830.
//! - The public classes `g_node`, `d_node`, `r_node`, `e_node`, `v_node`, and `p_node` have no
//!   methods and no type information. The application cannot read a node. Thus the C interface
//!   can give a different non-null value for each live node.
//! - The library calls back with node pointers. `DCM_erased_node` gets the node type and the
//!   node pointer (`DCM2_high_frustum_wrapper::erased_node` at 0x61d530 thru 0x61d940).
//!   `DCM_automatic_dimension` gets two g node pointers (`DCM2_dimension::output_auto_dimension`
//!   at 0x380ba0).
//! - The application gives node pointers back through callbacks. `DCM2_dimension_data::
//!   directed_distance` at 0x3845d0 gives the `void **` result of `DCM_directed_distance`
//!   without a change to `DCM2_d_node::directed_distance` at 0x401660. That function reads the
//!   value as a `DCM2_g_node *` and does virtual calls on it.
//! - `erase` deletes the node immediately. `DCM2_node::erase` at 0x72ff80 removes the node from its
//!   list and calls the deleting destructor. The original has no check for an erased pointer.
//! - Each node class calls `DCM_erased_node` for its node in its `erase` method, for example
//!   `DCM2_d_node::erase` at 0x414e70. `DCM2_g_node::erase` at 0x5fb5b0 calls the virtual `erase`
//!   of other objects first. Interpretation: these objects are the dependent nodes.
//! - The manager keeps a stack of the nodes in erase (`DCM2_idim_sys_manager::erasing` at
//!   0x68a700). `DCM2_idimension_system::erase_node` at 0x642420 does nothing for a node on this
//!   stack (`check_recursion` at 0x68a7f0). Thus an `erase` call from a callback is permitted.
//!
//! Thus the C interface must keep one stable pointer value for each live handle. It must also
//! find the handle from a pointer, because the application gives pointers back.

use core::num::NonZeroU32;

use crate::ffi::DCM_node_type;

macro_rules! handle {
    ($name:ident, $kind:literal) => {
        #[doc = concat!("A node of the kind `", $kind, "` of `DCM_node_type`.")]
        #[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
        pub struct $name(NonZeroU32);

        impl $name {
            /// Make a handle from an arena index. The index 0 gives `None`.
            #[must_use]
            pub const fn new(index: u32) -> Option<Self> {
                match NonZeroU32::new(index) {
                    Some(index) => Some(Self(index)),
                    None => None,
                }
            }

            /// Return the arena index of the node.
            #[must_use]
            pub const fn index(self) -> u32 {
                self.0.get()
            }
        }
    };
}

handle!(GNode, "DCM_G_NODE");
handle!(DNode, "DCM_D_NODE");
handle!(RNode, "DCM_R_NODE");
handle!(ENode, "DCM_E_NODE");
handle!(VNode, "DCM_V_NODE");
handle!(PNode, "DCM_P_NODE");
handle!(LoopDNode, "DCM_D_NODE");

impl VNode {
    /// Return the same node as a g node handle.
    ///
    /// A public v node is the internal class `DCM2_variable_g_node`, and the base class of this
    /// class is `DCM2_g_node`: its typeinfo at 0xde1200 has the base typeinfo 0xe0caf0. The wrapper
    /// `dimension_system::erase(v_node *)` at 0x3a2430 calls `DCM2_idim_sys_manager::erase`
    /// for a `DCM2_g_node`. Thus the g nodes and the v nodes share one arena.
    ///
    /// The internal class `DCM2_v_node` is a different class. It is the base of the internal
    /// d, r, and e nodes, not of the public v node.
    #[must_use]
    pub const fn as_g_node(self) -> GNode {
        GNode(self.0)
    }
}

/// A handle of one of the six node kinds.
///
/// The callback `DCM_erased_node(DCM_node_type, void *, void *)` gives the kind of the node and
/// the node. The library sends these kinds (`DCM2_high_frustum_wrapper::erased_node`):
///
/// - 0 for a g node (0x61d530)
/// - 1 for a d node (0x61d6e0)
/// - 2 for an r node (0x61d940)
/// - 3 for an e node (0x61d810)
/// - 4 for a v node (0x61d610)
/// - 5 for a p node (0x61d860).
///
/// A high-level PGM d node (a loop dimension of the profile manager, [`LoopDNode`]) is a
/// `DCM2_d_node` of the original, thus its kind is 1. It has its own arena in the port.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum AnyNode {
    /// A geometry node
    G(GNode),
    /// A dimension or constraint node
    D(DNode),
    /// A node that constrains one geometry node. `DCM2_idim_sys_manager::add_r` at 0x68f5c0
    /// takes one g node and returns a `DCM2_lock_r_node`
    R(RNode),
    /// An equation node
    E(ENode),
    /// A variable node
    V(VNode),
    /// A parameter node
    P(PNode),
    /// A high-level PGM d node: `DCM2_pgm_loop_d_node::erase` (0x828a60) sends its `erased_node`
    /// with the kind 1
    L(LoopDNode),
}

impl AnyNode {
    /// Return the value of `DCM_node_type` that the library gives for this kind of node.
    #[must_use]
    pub const fn node_type(self) -> DCM_node_type {
        match self {
            Self::G(_) => DCM_node_type::DCM_G_NODE,
            Self::D(_) | Self::L(_) => DCM_node_type::DCM_D_NODE,
            Self::R(_) => DCM_node_type::DCM_R_NODE,
            Self::E(_) => DCM_node_type::DCM_E_NODE,
            Self::V(_) => DCM_node_type::DCM_V_NODE,
            Self::P(_) => DCM_node_type::DCM_P_NODE,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn index_zero_gives_no_handle() {
        assert_eq!(GNode::new(0), None);
        assert_eq!(GNode::new(7).map(GNode::index), Some(7));
    }

    #[test]
    fn optional_handle_has_the_size_of_the_index() {
        assert_eq!(size_of::<Option<DNode>>(), size_of::<u32>());
    }

    #[test]
    fn v_node_keeps_its_index_as_g_node() {
        let v = VNode::new(5).expect("the index 5 is not zero");
        assert_eq!(v.as_g_node().index(), 5);
    }

    #[test]
    fn node_type_agrees_with_the_erased_node_callback() {
        let codes = [
            AnyNode::G(GNode::new(1).expect("index 1")),
            AnyNode::D(DNode::new(1).expect("index 1")),
            AnyNode::R(RNode::new(1).expect("index 1")),
            AnyNode::E(ENode::new(1).expect("index 1")),
            AnyNode::V(VNode::new(1).expect("index 1")),
            AnyNode::P(PNode::new(1).expect("index 1")),
            AnyNode::L(LoopDNode::new(1).expect("index 1")),
        ]
        .map(|node| node.node_type().0);
        assert_eq!(codes, [0, 1, 2, 3, 4, 5, 1]);
    }
}
