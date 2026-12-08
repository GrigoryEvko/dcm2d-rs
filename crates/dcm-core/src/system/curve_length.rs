//! The curve length d node: `DCM2_curve_length_d_node` (CURVE_LENGTH, 25, 0x140 bytes, constructor 0x2f4b70, vtable
//! 0xda5770) on one curve (task C.1nd).
//!
//! `DCM2_idimension_system::add_d(ad, g, false)` (0x631200, [`System::add_d_one`]) makes the d node with its two bonds on
//! the curve and a `DCM2_single_geometry_dimension_data` (refer to [`super::single_geometry`]). The two ends of the
//! d node are the two ends of the length on the curve, and each end has a help parameter. The application can put a
//! p node on each end (`DCM_parameter_node_at_end`, [`System::p_node_at_end`]).
//!
//! The class replaces these slots of `DCM2_d_node` (measured with `gdb` in the vtable):
//!
//! - slot 21 `erase` (0x2f4d20), slot 38 `all_connected` (0x2f4f30), slot 53 `initialise` (0x2f4dc0, which makes the
//!   solve object at +312), slot 58 `make_readout` (0x2f5000), and slot 60 `prune` (0x2f4570)
//! - slot 158 `set_n_constraints` (0x2f37a0): [`System::curve_length_set_n_constraints`]
//! - `measured_value` (0x2f4150), `external_measured_value`, `within_set` (0x2f3ae0), `internal_to_set` (0x2f4a60),
//!   `pseudo_fixed` (0x2f4470), `move_supports` (0x2f42d0), `numerical_resolve` (0x2f4f90), `model_satisfied`
//!   (0x6f9c90), `update_help_points` (0x2f3fe0), `get_help_parameters`, `update_parametric_help_data` (0x2f40f0),
//!   `constraint_solvability_state`, `solve_object`, `valid_within_scalable_set`, and `invalid_within_scalable_set`.
//!
//! The port keeps the class in the d node type: a d node of the type 25 is a curve length d node. Each path of the
//! port that reads one of the replaced slots of such a d node is a named stop, or the port of the slot.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, FixedState};
use super::p_node::PNode;
use crate::model::arena::Id;

/// Stop at a function of the curve length d node or of its solve object that has no port.
#[cold]
#[track_caller]
pub(crate) fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the curve length d node comes with task C.1nd")
}

impl<F: Application> System<F> {
    /// `DCM2_curve_length_d_node::set_n_constraints()` (slot 158, 0x2f37a0): the rows (+248) of the curve length d node
    /// `d` from the p nodes at its two ends. O(b) in the bonds of the curve, for the equal parameter search.
    ///
    /// Each end has a p node from `DCM2_g_node::parameter_node(g, h)` (0x854f50) of the curve g and the bond of the
    /// end. A p node counts if its fixed state (+248) is 0, if it has a variable (+144), or if
    /// `DCM2_p_node::equal_para(false)` (0x853e80) finds an equal parameter class. Then:
    ///
    /// - The p node of end 0 that counts gives v = 0 if its parameter bond (+120) has a d node whose slot 263
    ///   (`within_set`) is `true`, else v = −1. A p node that does not count, or no p node, gives v = 0.
    /// - The p node of end 1 that counts subtracts 1 from v, unless its parameter bond has a d node with `within_set`.
    ///   Then v gets 1 more if the p node of end 0 counts.
    ///
    /// With no p node, the rows are 0.
    pub(crate) fn curve_length_set_n_constraints(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let g = self.bonds[h1].g_node;
        let counts = |s: &Self, p: Option<Id<PNode>>| -> Option<bool> {
            let p = p?;
            let node = &s.p_nodes.nodes[p];
            let [b1, b2] = s.d_nodes[s.bonds[node.bond].d_node].bonds;
            let counted = node.fixed == FixedState::FIXED
                || node.variable.is_some()
                || s.find_equal_para(s.bonds[b1].g_node, s.bonds[b2].g_node, p, false)
                    .is_some();
            if !counted {
                return None;
            }
            Some(node.parameter_bond.is_some_and(|b| s.within_set(s.bonds[b].d_node)))
        };
        let first = counts(self, self.parameter_node_of_bond(g, h1));
        let second = counts(self, self.parameter_node_of_bond(g, h2));
        let mut rows = match first {
            Some(true) => 0,
            Some(false) => -1,
            None => 0,
        };
        if let Some(within) = second {
            if !within {
                rows -= 1;
            }
            if first.is_some() {
                rows += 1;
            }
        }
        self.d_nodes[d].rows = rows;
    }
}
