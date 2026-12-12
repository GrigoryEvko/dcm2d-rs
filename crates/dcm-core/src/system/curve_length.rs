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
//! of `sum_constraints`, `all_connected` (0x2694e0) in the two walks of the port, `resolvable` (0x2f5470),
//! `mark_resolved` (0x2f41b0), `resolve` (0x2f38f0, with the prune of the d node, 0x2f4570), and the erase with the d
//! node (0x2f4d20). The `DCM2_curve_length_solver` of the curve length scaling is in [`super::curve_length_solver`]:
//! its `initialise` runs. Its `solve` in `compute` (0x2f3b80) is a named stop. The row of the d node in a numerical
//! subdiagram is in `numeric/curve_length_row.rs`.

use std::collections::HashMap;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::equal_distance::EqualLink;
use super::nodes::{Bond, DNode, FixedState, GNode, Geometry, VNode};
use super::p_node::PNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::NodeStatus;

/// The bit 0x20 of the d node +296: an end with a fixed parameter (a PARAMETER_VALUE d node of a p node).
const D_FIXED_PARAMETER: u32 = 0x20;

/// The bit 0x40 of the d node +296: an end with an equal parameter value.
const D_EQUAL_PARAMETER: u32 = 0x40;

/// The type bits of the sets (0x4000380): the set types 7 thru 9 and the type 26.
const SET_BITS: u32 = 0x0400_0380;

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
    /// The `DCM2_curve_length_solver` (+536) of each solve object that has one. `None` is a solver whose
    /// `initialise_dependees` gave `false`: the original keeps that object with no dependees
    pub solvers: HashMap<Id<GNode>, Option<super::curve_length_solver::CurveLengthSolver>>,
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

    /// `DCM2_curve_length_solve_object::possibly_scalable()` (0x2f50b0) of the solve object of the curve length d node
    /// `d`. O(b) in the bonds of the curve.
    ///
    /// 1. Without the manager globals byte +238 (`DCM2_set_curve_length_scaling`), `false`.
    /// 2. The curve c (the g node of the first bond): a parametric curve of the application (the type 4) needs its
    ///    dependee data with the byte +32 and more than one condition, and a spline (the type 5) the dependence
    ///    `INTERP` (+40 is 1) with no interpolation condition of the type 3 in its list. Each other type gives `false`.
    /// 3. A fixed or frozen c (+140 is 0 or 1), or c in a set, gives `false`.
    /// 4. The p nodes of the two ends (`DCM2_g_node::parameter_node` of the bond and of its pair) need a fixed set
    ///    (`DCM2_p_node_util::fixed_set(p, false, false)`, null for no p node). Slot 66 of c must give `true` (limits).
    /// 5. The value of each p node (`DCM2_p_node::parameter_value`) must be in the parametric accuracy α (slot 187) of
    ///    lo or of hi: |v − lo| > α and |v − hi| > α (each `comisd` with `ja`) give `false`.
    /// 6. Then the flag on the dependees of c (with their identicals) and on c, and the walk of the active bonds of c
    ///    from the head: an interpolation d node (slot 255), or a curve length d node other than `d`, gives `false`, and
    ///    so does a pair bond on a g node with no flag. Else the result is `true`.
    ///
    /// # Panics
    ///
    /// For a parametric curve (its dependee data): task C.1nd.
    fn curve_length_possibly_scalable(&self, d: Id<DNode>) -> bool {
        if !self.curve_length_scaling() {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let curve = self.bonds[h1].g_node;
        match self.geometry(curve).kind {
            GeometryKind::PARAMETRIC => not_ported(
                "DCM2_g_node::dependee_data (the conditions of a DCM2_cl_dependee_data) in possibly_scalable",
                0x2f_50b0,
            ),
            GeometryKind::SPLINE => {
                let spline = self.spline(curve);
                if spline.dependence != 1 || spline.conditions.iter().any(|c| c.kind == 3) {
                    return false;
                }
            }
            _ => return false,
        }
        if self.g_nodes[curve].fixed.0 <= 1 || self.my_set(curve).is_some() {
            return false;
        }
        let p1 = self.parameter_node_of_bond(curve, h1);
        let p2 = self.parameter_node_of_bond(curve, h2);
        let (Some(p1), Some(p2)) = (p1, p2) else {
            return false;
        };
        if self.fixed_set(p1).is_none() || self.fixed_set(p2).is_none() {
            return false;
        }
        let limits = self.spline(curve).limits;
        if !limits.limited {
            return false;
        }
        let (v1, v2) = (self.p_node_parameter_value(p1), self.p_node_parameter_value(p2));
        let accuracy = limits.accuracy(self.globals.resolutions.relative);
        let away = |v: f64| (v - limits.lo).abs() > accuracy && (v - limits.hi).abs() > accuracy;
        if away(v1) || away(v2) {
            return false;
        }
        // Slot 128 of c with `true` (`set_flag_on_dependees`, 0x277310: slot 36 of the node data with the identicals),
        // then slot 18 (`set_flag`) of c itself.
        let mut flagged = std::collections::HashSet::new();
        self.flag_dependees(curve, true, &mut flagged);
        flagged.insert(curve);
        for h in self.active_bonds(curve) {
            let other_d = self.bonds[h].d_node;
            // Slot 255 of the d node (`DCM2_d_node::interp_d_node`, 0x2878d0): the port makes no `DCM2_interp_d_node`
            // (0x53f5c0), thus it gives null. Another curve length d node on the curve ends the walk with `false`.
            if other_d != d && self.d_nodes[other_d].kind.0 == 25 {
                return false;
            }
            // The g node of the pair of the bond: a node with no flag (not a dependee of c) gives `false`.
            if let Some(pair) = self.bonds[h].pair
                && !flagged.contains(&self.bonds[pair].g_node)
            {
                return false;
            }
        }
        true
    }

    /// `DCM2_curve_length_solve_object::resolvable(&alt, null, true, null)` (slot 165, 0x2f5470) of the solve object
    /// `g`: the code 4 (resolvable) or 0. The alt is the solve object, and the stack gets nothing. O(b) in the bonds
    /// of the curve.
    ///
    /// 1. A solve object in a set gives slot 165 of the set.
    /// 2. `possibly_scalable` (0x2f50b0, [`Self::curve_length_possibly_scalable`]): `true` makes a new
    ///    `DCM2_curve_length_solver` (+536) and its `initialise` ([`Self::cl_solver_initialise`]). The codes 3 and 4
    ///    keep the solver and give 4. The codes 0 and 2 delete the solver, and the code 1 keeps it. Each of 0, 1, and
    ///    2 goes to step 3. The levels of [`Self::curve_length_solve_mark_resolved`] give the resolve order of two
    ///    solve objects (feat 1943).
    /// 3. The p nodes of the two ends (`DCM2_g_node::parameter_node`, 0x854f50, of the curve and each bond): with one
    ///    of them missing, the code is 4. A p node with a variable (+144) gives 0.
    /// 4. With the fixed states f1 and f2 (+248, 0 is fixed) and the equal parameter classes e1 and e2
    ///    (`equal_para(true)`): if p1 is fixed or has a class, the code is 4 for p2 free with no class and (e1 null or
    ///    p1 free), else 0. Else the code is 4 for e2 null or p2 free.
    ///
    /// # Panics
    ///
    /// For a solve object in a set, and for the panics of [`Self::curve_length_possibly_scalable`] and of
    /// [`Self::cl_solver_initialise`].
    pub(crate) fn curve_length_solve_resolvable(&mut self, g: Id<GNode>) -> i32 {
        let d = self.curve_length_solve_d_node(g).expect("a curve length solve object");
        if self.my_set(g).is_some() {
            not_ported(
                "slot 165 of the set of a curve length solve object (resolvable)",
                0x2f_5470,
            );
        }
        if self.curve_length_possibly_scalable(d) {
            // A new solver replaces the old one. The original keeps it at +536 for the codes 1, 3, and 4 of its
            // `initialise` (0x32a070), and deletes it for 0 and 2.
            let (code, solver) = self.cl_solver_initialise(d);
            // The codes 3 and 4 give 4 with the solver.
            if matches!(code, 3 | 4) {
                self.curve_length_solve.solvers.insert(g, solver);
                return 4;
            }
            self.curve_length_solve.solvers.remove(&g);
            if code == 1 {
                self.curve_length_solve.solvers.insert(g, solver);
            }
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

    /// `DCM2_curve_length_solve_object::mark_resolved(alt, want, prune)` (slot 178, 0x2f41b0) of the solve object `g`:
    /// the level 4, 2, or 0. O(b) in the bonds of the curve.
    ///
    /// 1. Slot 165 ([`Self::curve_length_solve_resolvable`]) gives the code, which goes into +288. A code other than
    ///    4 gives 0.
    /// 2. The p nodes of the two ends (`DCM2_g_node::parameter_node`, 0x854f50): with one of them missing, the level
    ///    is 4.
    /// 3. With the fixed states f1 and f2 (+248, 0 is fixed) and the equal parameter classes e1 and e2
    ///    (`equal_para(true)`): an end 1 that is free with no class gives 2 if end 2 is fixed with a class, else 4.
    ///    Else an end 2 that is free with no class gives 2 if end 1 is fixed with a class, else 4. Else the level is 2.
    ///
    /// Measured with `gdb` in feat 1943: the solve object with no solver gives the level 4 and goes first, and the one
    /// with the solver gives 2. `empty_unknown_list` puts them on two lists, thus the original resolves the first one
    /// first.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::curve_length_solve_resolvable`].
    pub(crate) fn curve_length_solve_mark_resolved(&mut self, g: Id<GNode>) -> i32 {
        let code = self.curve_length_solve_resolvable(g);
        self.g_nodes[g].resolvable_type = code;
        if code != 4 {
            return 0;
        }
        let d = self.curve_length_solve_d_node(g).expect("a curve length solve object");
        let [h1, h2] = self.d_nodes[d].bonds;
        let curve = self.bonds[h1].g_node;
        let (Some(p1), Some(p2)) = (
            self.parameter_node_of_bond(curve, h1),
            self.parameter_node_of_bond(curve, h2),
        ) else {
            return 4;
        };
        let e1 = self.p_node_equal_para(p1, true).is_some();
        let e2 = self.p_node_equal_para(p2, true).is_some();
        let (f1, f2) = (self.p_nodes.nodes[p1].fixed.0, self.p_nodes.nodes[p2].fixed.0);
        if f1 != 0 && !e1 {
            return if f2 == 0 && e2 { 2 } else { 4 };
        }
        if f2 != 0 && !e2 {
            return if f1 == 0 && e1 { 2 } else { 4 };
        }
        2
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

    /// `DCM2_curve_length_d_node::within_set()` (slot 263, 0x2f3ae0) of the curve length d node `d`: `true` if the p
    /// node of each end (`DCM2_g_node::parameter_node`, 0x854f50) is fixed (+248 is 0) and the graph node of the first
    /// bond (the set of the curve, or the curve) has a set type bit (0x4000380). O(b) in the bonds of the curve.
    #[must_use]
    pub(crate) fn curve_length_within_set(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let curve = self.bonds[h1].g_node;
        let fixed = |p: Option<Id<PNode>>| p.is_some_and(|p| self.p_nodes.nodes[p].fixed == FixedState::FIXED);
        let first = fixed(self.parameter_node_of_bond(curve, h1));
        if !fixed(self.parameter_node_of_bond(curve, h2)) {
            return false;
        }
        let graph = self.my_set(curve).unwrap_or(curve);
        first && self.geometry(graph).type_bit & SET_BITS != 0
    }

    /// `DCM2_curve_length_d_node::erase()` (slot 21, 0x2f4d20) before the base erase: the solve object (+312) of `d`
    /// goes. Slot 21 of the solve object is `DCM2_curve_length_solve_object::erase` (0x2f4c30): +312 of the d node gets
    /// null, the `DCM2_curve_length_solver` (+536) goes, and then `DCM2_g_node::erase` of the solve object. O(1), plus
    /// the erase of the g node.
    pub(crate) fn erase_curve_length_solve_object(&mut self, d: Id<DNode>) {
        let Some(g) = self.curve_length_solve.of_d.remove(&d) else {
            return;
        };
        self.curve_length_solve.d_of.remove(&g);
        self.curve_length_solve.solvers.remove(&g);
        self.erase_g_node(g);
    }

    /// `DCM2_curve_length_d_node::prune(status)` (slot 58, 0x2f4570) of the curve length d node `d`. The result is
    /// `true`. O(b) in the bonds of the curve, plus the moves of the equal parameters.
    ///
    /// 1. With the bit 0x20 of +296: `find_pnodes` (0x8564b0) gives the p node of each end, the first bond first. A p
    ///    node whose bond (+112) is in `d`, with a parameter bond (+120) and no active equal parameter class
    ///    (`equal_para(true)`, 0x853e80), makes the PARAMETER_VALUE d node of its parameter bond passive
    ///    (`make_passive`) and gives it the status 14 (slot 29).
    /// 2. With the bit 0x40: the walk takes the active bonds of the curve (the count +16), from the head. A bond whose
    ///    partner is the partner of the first bond of `d` (the curve), with an internal equal parameter value
    ///    (`an_internal_equal_parameter_value`, 0x40caa0) that has no walk flag, a p node that is not fixed (+248 is
    ///    not 0), and the bond of the p node in `d`, gives its d node the flag and puts it onto a stack. Then each d
    ///    node of the stack, from the top (the newest): the flag goes, `equal_d_resolved` (0x482b00), `make_passive`,
    ///    the status 14, and slot 369 of its equal size (`move_equal_v_dependent`, 0x489450) with the unknown list
    ///    (+56) of the partition of its first bond.
    /// 3. `make_passive` of `d` and the status `status` (slot 29).
    pub(crate) fn curve_length_prune(&mut self, d: Id<DNode>, status: NodeStatus) -> bool {
        let flags = self.d_nodes[d].flags;
        if flags & D_FIXED_PARAMETER != 0 {
            for p in self.find_pnodes(d).into_iter().flatten() {
                let node = &self.p_nodes.nodes[p];
                if self.bonds[node.bond].d_node != d {
                    continue;
                }
                let Some(parameter) = node.parameter_bond else {
                    continue;
                };
                if self.p_node_equal_para(p, true).is_some() {
                    continue;
                }
                let value = self.bonds[parameter].d_node;
                self.make_passive(value);
                self.set_d_status(value, NodeStatus::Pruned as i32);
            }
        }
        if flags & D_EQUAL_PARAMETER != 0 {
            let h1 = self.d_nodes[d].bonds[0];
            let curve = self.bonds[h1].g_node;
            let partner = self.other_node(h1);
            let count = usize::try_from(self.g_nodes[curve].bond_counts.0[0]).unwrap_or(0);
            let bonds: Vec<Id<Bond>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[curve].bonds)
                .into_iter()
                .take(count)
                .collect();
            // The stack of the original grows downward: the pops below take the newest d node first.
            let mut stack: Vec<Id<DNode>> = Vec::new();
            for h in bonds {
                if self.other_node(h) != partner {
                    continue;
                }
                let x = self.bonds[h].d_node;
                let node = &self.d_nodes[x];
                let Some(EqualLink::Parameter { p_node, .. }) = node.equal else {
                    continue;
                };
                if stack.contains(&x) || node.kind != ConstraintKind::PARAMETER_VALUE {
                    continue;
                }
                let pn = &self.p_nodes.nodes[p_node];
                if pn.fixed == FixedState::FIXED || self.bonds[pn.bond].d_node != d {
                    continue;
                }
                stack.push(x);
            }
            while let Some(x) = stack.pop() {
                let size = self
                    .equal_size_of_d(x)
                    .expect("an internal equal parameter value has its equal parameter");
                self.equal_d_resolved(x);
                self.make_passive(x);
                self.set_d_status(x, NodeStatus::Pruned as i32);
                let g = self.bonds[self.d_nodes[x].bonds[0]].g_node;
                let p = self.partition_of(g);
                let unknown = self.partitions[p].unknown;
                self.move_equal_v_dependent_of(p, size, unknown);
            }
        }
        self.make_passive(d);
        self.set_d_status(d, status as i32);
        true
    }

    /// `DCM2_curve_length_solve_object::resolve(R, U, D)` (slot 174, 0x2f38f0) of the solve object `g` in the
    /// partition `p`. The result is `true` if the solve object resolves. O(b) in the bonds of the curve, plus the
    /// moves.
    ///
    /// 1. With no `DCM2_curve_length_solver` (+536): slot 165 ([`Self::curve_length_solve_resolvable`]) must give 4,
    ///    else the result is `false`. With a solver: a new solver replaces it ([`Self::cl_solver_initialise`]), and
    ///    a code that is not more than 2 gives `false`.
    /// 2. The root number of `g` (`set_root_number`, `override_values`) is 1 if the parameter (slot 4 with `true`) of
    ///    the help object of end 0 is more than that of end 1, else 0.
    /// 3. The status 11 (slot 29), the head of R (slot 20), the plan sequence (+80) from the counter +2524 of the
    ///    system, which then increases by 1, and `remove_depth` (no depth in the port).
    /// 4. Slot 58 of the d node with the status 11 ([`Self::curve_length_prune`]).
    /// 5. A d node with a cf node (+128): `DCM2_ap_node::passify` of the cf node, then slot 177 of its variable
    ///    (`move_now_resolvable_to_unknown_list`) with U.
    /// 6. Slot 177 of the curve (the graph node of the first bond) with U.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::curve_length_solve_resolvable`] (a solve object in a set) and of
    /// [`Self::cl_solver_initialise`], for the variable of a chain on the d node (task C.1nd), and for an end with no help parameter.
    pub(crate) fn curve_length_solve_resolve(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let d = self.curve_length_solve_d_node(g).expect("a curve length solve object");
        if self.curve_length_solve.solvers.contains_key(&g) {
            // A new solver replaces the old one, and stays also for a code that is not more than 2.
            let (code, solver) = self.cl_solver_initialise(d);
            self.curve_length_solve.solvers.insert(g, solver);
            if code <= 2 {
                return false;
            }
        } else if self.curve_length_solve_resolvable(g) != 4 {
            return false;
        }
        let state = self.globals.apply_state;
        let parameter = |s: &Self, i: usize| {
            s.d_nodes[d].data.parameters[i]
                .expect("each end of a curve length d node has a help parameter")
                .help
                .parameter(state, true)
        };
        let (t0, t1) = (parameter(self, 0), parameter(self, 1));
        self.set_root_number_all(g, i32::from(t0 > t1));
        self.set_node_status(g, NodeStatus::Resolved as i32);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[g].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.curve_length_prune(d, NodeStatus::Resolved);
        if let Some(v) = self.v_variable_g(VNode::D(d)) {
            if !self.is_public_variable(v) {
                not_ported(
                    "the variable of a chain on a curve length d node in DCM2_curve_length_solve_object::resolve",
                    0x2f_38f0,
                );
            }
            self.set_dimension_cf_passive(v, true);
            self.move_now_resolvable_to_unknown_list(p, v, unknown);
        }
        let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        self.move_now_resolvable_to_unknown_list(p, curve, unknown);
        true
    }
}
