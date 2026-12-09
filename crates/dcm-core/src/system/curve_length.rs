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
//!
//! The solve object (+312, [`SolveObjects`]) has these slots of the port: the make in `initialise`, the base slots
//! of `sum_constraints`, `all_connected` (0x2694e0) in the two walks of the port, and `resolvable` (0x2f5470). Its
//! `resolve` (0x2f38f0, with the prune of the d node, 0x2f4570), its `compute` (0x2f3b80), its erase (0x2f4c30), and
//! the `DCM2_curve_length_solver` of the curve length scaling are named stops. The row of the d node in a numerical
//! subdiagram is in `numeric/curve_length_row.rs`.

use std::collections::HashMap;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, FixedState, GNode, Geometry};
use super::p_node::PNode;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};

/// Stop at a function of the curve length d node or of its solve object that has no port.
#[cold]
#[track_caller]
pub(crate) fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the curve length d node comes with task C.1nd")
}

/// The solve objects of the curve length d nodes: `DCM2_curve_length_solve_object` (0x220 bytes, constructor
/// 0x2f4b20, vtable 0xda4bf8), a g node of the type `NOT_GEOMETRY` (23). The d node keeps the solve object at +312,
/// and the solve object keeps the d node at +528 and its `DCM2_curve_length_solver` at +536 (null after the
/// constructor).
#[derive(Clone, Debug, Default)]
pub struct SolveObjects {
    /// The solve object (+312) of each d node that has one
    pub of_d: HashMap<Id<DNode>, Id<GNode>>,
    /// The d node (+528) of each solve object
    pub d_of: HashMap<Id<GNode>, Id<DNode>>,
}

impl<F: Application> System<F> {
    /// Return the curve length d node (+528) of `g` if `g` is a curve length solve object
    /// (`a_curve_length_solve_object`, slot 0x2f5660), else `None`. O(1).
    #[must_use]
    pub fn curve_length_solve_d_node(&self, g: Id<GNode>) -> Option<Id<DNode>> {
        self.curve_length_solve.d_of.get(&g).copied()
    }

    /// Slot 305 (`solve_object`, 0x2f5670) of the curve length d node `d`: its solve object (+312). O(1).
    ///
    /// # Panics
    ///
    /// For a d node with no solve object: a walk before the first `initialise` of the d node reads the null pointer
    /// (task C.1nd).
    #[must_use]
    pub fn curve_length_solve_object(&self, d: Id<DNode>) -> Id<GNode> {
        self.curve_length_solve.of_d.get(&d).copied().unwrap_or_else(|| {
            not_ported(
                "the null solve object (+312) of DCM2_curve_length_d_node::solve_object before its initialise",
                0x2f_5670,
            )
        })
    }

    /// `DCM2_p_node::equal_para(active_only)` (0x853e80) of the p node `p`: `find_equal_para` on the two g nodes of
    /// the d node of its bond (+112). O(b) in the bonds.
    fn p_node_equal_para(&self, p: Id<PNode>, active_only: bool) -> Option<Id<GNode>> {
        let node = &self.p_nodes.nodes[p];
        let [b1, b2] = self.d_nodes[self.bonds[node.bond].d_node].bonds;
        self.find_equal_para(self.bonds[b1].g_node, self.bonds[b2].g_node, p, active_only)
    }

    /// `DCM2_curve_length_solve_object::resolvable(&alt, null, true, null)` (slot 165, 0x2f5470) of the solve object
    /// `g`: the code 4 (resolvable) or 0. The alt is the solve object, and the stack gets nothing. O(b) in the bonds
    /// of the curve.
    ///
    /// 1. A solve object in a set gives slot 165 of the set.
    /// 2. `possibly_scalable` (0x2f50b0) gives `false` without the manager globals byte +238
    ///    (`DCM2_set_curve_length_scaling`).
    /// 3. The p nodes of the two ends (`DCM2_g_node::parameter_node`, 0x854f50, of the curve and each bond): with one
    ///    of them missing, the code is 4. A p node with a variable (+144) gives 0.
    /// 4. With the fixed states f1 and f2 (+248, 0 is fixed) and the equal parameter classes e1 and e2
    ///    (`equal_para(true)`): if p1 is fixed or has a class, the code is 4 for p2 free with no class and (e1 null or
    ///    p1 free), else 0. Else the code is 4 for e2 null or p2 free.
    ///
    /// # Panics
    ///
    /// For a solve object in a set, and with the byte +238 (the `DCM2_curve_length_solver`, task C.1nd).
    pub(crate) fn curve_length_solve_resolvable(&self, g: Id<GNode>) -> i32 {
        let d = self.curve_length_solve_d_node(g).expect("a curve length solve object");
        if self.my_set(g).is_some() {
            not_ported(
                "slot 165 of the set of a curve length solve object (resolvable)",
                0x2f_5470,
            );
        }
        if self.curve_length_scaling() {
            not_ported(
                "DCM2_curve_length_solve_object::possibly_scalable with the curve length scaling (the solver)",
                0x2f_50b0,
            );
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let curve = self.bonds[h1].g_node;
        let (Some(p1), Some(p2)) = (
            self.parameter_node_of_bond(curve, h1),
            self.parameter_node_of_bond(curve, h2),
        ) else {
            return 4;
        };
        let (n1, n2) = (&self.p_nodes.nodes[p1], &self.p_nodes.nodes[p2]);
        if n1.variable.is_some() || n2.variable.is_some() {
            return 0;
        }
        let (f1, f2) = (n1.fixed.0, n2.fixed.0);
        let e1 = self.p_node_equal_para(p1, true);
        let e2 = self.p_node_equal_para(p2, true);
        if f1 == 0 || e1.is_some() {
            if f2 != 0 && e2.is_none() {
                return 4 * i32::from(e1.is_none() || f1 != 0);
            }
            return 0;
        }
        4 * i32::from(e2.is_none() || f2 != 0)
    }

    /// The first part of `DCM2_curve_length_d_node::initialise(a1, a2, a3)` (slot 53, 0x2f4dc0): a d node with no
    /// solve object (+312) makes one, then the base `DCM2_d_node::initialise` runs (the caller does it). O(1).
    ///
    /// The solve object is a g node of the type `NOT_GEOMETRY` (23) with no application pointer: the g node
    /// constructor (0x5e4ee0, the six flags false) puts it at the head of the unknown list (+56) of the partition of
    /// the curve (slot 28 of the g node of the first bond), and takes the next handle. The solve object has no
    /// `initialise` of its own: `DCM2_g_node::initialise` (0x5fa9b0) follows at once.
    pub(crate) fn initialise_curve_length_solve_object(&mut self, d: Id<DNode>) {
        if self.curve_length_solve.of_d.contains_key(&d) {
            return;
        }
        let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let p = self.partition_of(curve);
        let geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        let bonds = self.bond_lists.insert(NodeList::new());
        let g = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        self.curve_length_solve.of_d.insert(d, g);
        self.curve_length_solve.d_of.insert(g, d);
        self.initialise_g_node(p, g);
    }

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
