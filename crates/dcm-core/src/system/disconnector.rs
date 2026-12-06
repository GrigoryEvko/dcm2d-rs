//! The disconnector s index of the localised modes: `DCM2_g_node::disconnector_s_index` (0x90ab70, task K.5).
//!
//! In a localised mode (4 or 5), `calculate_s_index` (0x90fa80) asks this function for a better s index of a node
//! whose supports come from two sides of the graph depths: some supports are deeper than the node, and the others
//! are not. The function moves the node onto the fixed side and measures the s index again.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, GNode};
use crate::model::arena::Id;

/// The maximum count of the supports of `disconnector_s_index`.
const MAX_SUPPORTS: usize = 3;

impl<F: Application> System<F> {
    /// `DCM2_g_node::disconnector_s_index(stack, solver, &v)` (0x90ab70) of `g`. `stack` holds the supports from
    /// the top of the stack of `calculate_s_index`. The result is the new value v, or `None` (the result 0). O(n) in
    /// the supports.
    ///
    /// 1. Without the type classes (`use_type_classes`: the manager globals byte +16, option 1038100, or option
    ///    10510 more than 0), the result is `None`.
    /// 2. More than three supports, or no support, give `None`.
    /// 3. With D the depth of `g` (+272): a support whose other end has a depth more than D is deep. A support whose
    ///    other end has a depth less than D, or the depth 1, is shallow. A support with the depth D (not 1) is
    ///    neither, and gives `None`. There must be one deep and one shallow support or more.
    ///
    /// # Panics
    ///
    /// For the steps after the depth test (the fixed members of the type classes of the shallow supports, the
    /// transforms to coincide, and the compute of the solver): task K.5. A port of the case with no fixed member (a
    /// failed `compute(T)` of the solver gives sin 2.5°) moved 5 api models from this stop to a difference and 3 to
    /// "agree" (task C.1ll): the api seed 3949 then computes one s index less than the original in `resolve_level`
    /// (`ensure_s_index_set`), thus the case stays a stop.
    #[must_use]
    pub fn disconnector_s_index(&self, g: Id<GNode>, stack: &[Id<Bond>]) -> Option<f64> {
        if !self.use_type_classes() || stack.is_empty() || stack.len() > MAX_SUPPORTS {
            return None;
        }
        let depth = self.g_nodes[g].depth;
        let (mut deep, mut shallow) = (0, 0);
        for &h in stack {
            let d = self.g_nodes[self.other_node(h)].depth;
            if d > depth {
                deep += 1;
            } else if d < depth || d == 1 {
                shallow += 1;
            }
        }
        if deep == 0 || shallow == 0 || deep + shallow != stack.len() {
            return None;
        }
        panic!(
            "the steps of DCM2_g_node::disconnector_s_index (0x90ab70) after the depth test ({deep} deep and {shallow} \
             shallow supports) come with task K.5"
        )
    }
}
