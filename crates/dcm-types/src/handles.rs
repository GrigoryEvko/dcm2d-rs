//! Typed identifiers for the nodes of one dimension system.
//!
//! The original library gives the application a raw pointer for each node. The Rust interface
//! gives a typed index into the arena of the dimension system. The C interface converts
//! between the two. An index starts at 1, thus `Option<handle>` has the size of the index.

use core::num::NonZeroU32;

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
}
