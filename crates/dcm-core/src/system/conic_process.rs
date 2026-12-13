//! The pre-process of the conics: `DCM2_idimension_system::process_conic_constraints` (0x309e30), step 1 of
//! `pre_process_constraints`, and `DCM2_idimension_system::process_conic_g_nodes` (0x312420), step 16.
//!
//! For each conic of the unknown list, `DCM2_conic_g_node_data::process_conic` (0x3103f0) makes the internal nodes of
//! the conic in the system dimension list (+144 of the partition):
//!
//! - The rho variable: a `DCM2_rho_variable_g_node` (type 13) with the rho of the conic as its value, in the unknown
//!   list, and a `DCM_DEPENDENCE` (15) between the conic and the variable. The first bond is on the conic, thus the
//!   conic is the dependent.
//! - One `DCM_DEPENDENCE` between the conic and each control point. A control vector gets an internal point g node at
//!   its position first.
//! - A COINCIDENT with a fixed help parameter at each end of a Bezier conic (`add_implied_control_point_cois`,
//!   0x310310): the control point 0 at the parameter 0, and the last control point at 1.

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::conic::{FIXED_RHO_BEZIER, FIXED_SHAPE_BEZIER, PARABOLA, RIGID, SCALABLE};
use super::e_node::{Bounds, ENode, EType, Equation, Term};
use super::nodes::{Bond, DNode, FixedState, GNode, Geometry, RNode, UNMOVABLE_IF_FIXED};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::NodeStatus;
use crate::model::view::ApplyState;

/// The type bits of a set geometry (0x4000380): `process_conics` walks the members of such a node (slot 26).
const SET_TYPE_BITS: u32 = 0x400_0380;
/// The bit 5 of the flag word +488: `process_rigid_stack` gives a control point with it a `DCM2_clone_g_node`.
const G_FLAG_CLONE: u32 = 0x20;
/// The bit 0 of d node +296: a d node that the bond walk of `process_rigid_stack` does not stack.
const D_BIT_0: u32 = 1;
/// The bits 0x20 and 0x40 of d node +296 (a fixed parameter, an equal parameter).
const D_PARAMETER_BITS: u32 = 0x60;
/// The bit 0x20 of d node +296 (a fixed parameter).
const D_FIXED_PARAMETER: u32 = 0x20;
/// The bit 1 of d node +296, which the static `prune` (0x307cc0) writes.
const D_PRUNED: u32 = 2;
/// The types of `DCM2_between_fixed_type` (0x540dc0): the bits of 0x3000000010F4 for the types 0 to 45.
const BETWEEN_FIXED_TYPES: u64 = 0x3000_0000_10F4;
/// The status 14 (`PRUNED`) of the static `prune`.
const PRUNED: i32 = 14;
/// The status 4 (`BETWEEN_FIXED`) of the static `prune`.
const BETWEEN_FIXED: i32 = 4;
/// The key of option 10390 (`FAIL_DEGENERATE_CONICS`)
const FAIL_DEGENERATE_CONICS: i32 = 10390;
/// The status `UNRESOLVED` of `DCM2_g_node::set_status` in `process_conic`.
const UNRESOLVED: i32 = 1;
/// The kind (+556) of a rho variable: the constructor 0xb7da80 writes 3.
const RHO_KIND: i32 = 3;
/// The internal status 2 (`NOT_RESOLVABLE`) of `pre_process_circular`.
const NOT_RESOLVABLE: i32 = 2;
/// The internal status that `DCM2_r_node::prune` (0x942a40) writes.
const R_PRUNED: i32 = 11;

/// The data of a `DCM2_rho_variable_g_node` (0x240 bytes, constructor 0x92cd90): the conic (+568) and the scalar
/// freedom of its `DCM2_variable` (the geometry +208, constructor `DCM2_variable(null, g2, mg, 1)`).
#[derive(Clone, PartialEq, Debug)]
pub struct RhoVariable {
    /// The conic of the variable (+568)
    pub conic: Id<GNode>,
    /// The start value of the scalar freedom (+56): `initialise_value` writes the rho of the conic
    pub start: f64,
    /// The five transforms of the scalar freedom (+64 thru +96)
    pub transforms: [f64; 5],
    /// The kind (+556): 3
    pub kind: i32,
    /// The byte +128 of the scalar freedom: the constructor (0x59a3b0) writes 1, and slot 75 of the node
    /// (`DCM2_variable_g_node::set_undo_for_dynamic`, 0xb7be10) writes its argument
    pub undo_for_dynamic: bool,
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::process_conic_constraints()` (0x309e30) on the partition `p`. O(d) in the d nodes.
    ///
    /// Each d node of the dimension list with an active first bond (+52 is not 1) and `confocal_not_concentric`
    /// (0x408500: a CONCENTRIC with a conic at one end) gets a `CONIC_CONSTRAINT` d node and becomes passive.
    ///
    /// # Panics
    ///
    /// For such a d node: the `CONIC_CONSTRAINT` comes with task C.1et.
    pub(crate) fn process_conic_constraints(&self, p: Id<Partition>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let node = &self.d_nodes[d];
            if node.kind != ConstraintKind::CONCENTRIC || self.bonds[node.bonds[0]].passive {
                continue;
            }
            let conic = node
                .bonds
                .iter()
                .any(|&h| self.geometry(self.bonds[h].g_node).kind == GeometryKind::CONIC);
            assert!(
                !conic,
                "the CONIC_CONSTRAINT of a CONCENTRIC with a conic in process_conic_constraints (0x309e30) comes with \
                 task C.1et"
            );
        }
    }

    /// `DCM2_idimension_system::process_conic_g_nodes()` (0x312420) on the partition `p`. O(c n) for c conics with n
    /// control points.
    ///
    /// With the conic count of the global data (+32) at 0, the result is `false`. Else `process_conics(unknown,
    /// unknown, system dimension list)` (0x3109f0) and `process_rigid(unknown, system dimension list)` (0x311e20), and
    /// the result is `true`. The last commands 4 and 7 (+2800) also call `apply_conic_shape_changes` (0x307bd0) on the
    /// unknown list before (with `true`) and after (with `false`): it acts only with a shape changer (node data +72),
    /// which the port does not make.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::process_conic`] and [`Self::process_rigid_conics`], and for a set node (task B.5).
    pub(crate) fn process_conic_g_nodes(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.conics == 0 {
            return false;
        }
        let (unknown, system) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        self.process_conics(unknown, unknown, system);
        self.process_rigid_conics(unknown);
        true
    }

    /// `process_conics(a1, a2, D)` (0x3109f0): [`Self::process_conic`] on each conic of the list `a1`, from the head,
    /// with the list `a2` and the d node list `d`. O(c n) for c conics with n control points.
    ///
    /// The original reads the head of the list again after each conic. `process_conic` puts the new nodes at the head
    /// of `a2`, thus the walk of the snapshot of `a1` gives the same nodes.
    ///
    /// A node with the set type bits (0x4000380) gets the same walk on its member list (slot 26), with the same `a2`
    /// and `d`.
    ///
    /// # Panics
    ///
    /// For a node with the set type bits and no member list in the port (a relative transform node, task B.5).
    fn process_conics(&mut self, a1: Id<NodeList<GNode>>, a2: Id<NodeList<GNode>>, d: Id<NodeList<DNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, a1) {
            let geometry = self.geometry(g);
            if geometry.kind == GeometryKind::CONIC {
                self.process_conic(g, a2, d);
            } else if geometry.type_bit & SET_TYPE_BITS != 0 {
                assert!(
                    self.is_app_set(g),
                    "the members of a node with no member list in process_conics (0x3109f0) come with task B.5"
                );
                let members = self.set_members_list(g);
                self.process_conics(members, a2, d);
            }
        }
    }

    /// `process_rigid(list, D)` (0x311e20) with the system dimension list `d`. O(c) in the conics, plus the stacks.
    ///
    /// The walk of `list` from the head puts each conic on one of two stacks:
    ///
    /// - A conic in a set (`my_set(false)`): the rigid stack for a set of the type 10, the scalable stack for the type
    ///   7. A set of a different type gets no stack.
    /// - A conic with no set: the rigid stack if it is rigid (slot 24 of the node data), fixed (+140 is 0), with fixed
    ///   offsets (`DCM2_g_node::fixed_offsets`, 0x76a880), or with the bit 3 of +492. Else the scalable stack if it is
    ///   scalable (slot 26).
    ///
    /// Then `process_rigid_stack` (0x310a90) of the rigid stack with `false`, and of the scalable stack with `true`
    /// ([`Self::process_rigid_stack`]). The original gives the system dimension list to `process_rigid_stack`, which
    /// uses it only for the constraint of a `DCM2_clone_g_node` (a stop of the port).
    fn process_rigid_conics(&mut self, list: Id<NodeList<GNode>>) {
        let (mut rigid, mut scalable) = (Vec::new(), Vec::new());
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).kind != GeometryKind::CONIC {
                continue;
            }
            if let Some(set) = self.my_set(g) {
                match self.geometry(set).kind.0 {
                    10 => rigid.push(g),
                    7 => scalable.push(g),
                    _ => {}
                }
                continue;
            }
            let rigidity = self.conic(g).rigidity;
            if rigidity == RIGID
                || self.g_nodes[g].fixed == FixedState::FIXED
                || self.fixed_offsets_of(g)
                || self.g_nodes[g].flags_492 & UNMOVABLE_IF_FIXED != 0
            {
                rigid.push(g);
            } else if rigidity == SCALABLE {
                scalable.push(g);
            }
        }
        self.process_rigid_stack(&rigid, list, false);
        self.process_rigid_stack(&scalable, list, true);
    }

    /// The static `process_rigid_stack(stack, list, D, scalable)` (0x310a90). The conics come from the top of the
    /// stack (`stack` holds them from the bottom). `list` is the g list of the new sets, and `d` the system dimension
    /// list. O(s (b + n)) for s conics with b bonds and n control points.
    ///
    /// For each conic g:
    ///
    /// 1. The set S is the set of g (`my_set`), and the flag `own` is `true`. Else a new internal set of the type 10
    ///    ([`Self::new_internal_set`]) adds 1 to the count of the sets of the global data (+116), and `own` is
    ///    `false`. Then slot 194 of S (`initialise`) and `add_to_set(g, S)`.
    /// 2. A frozen g (+140 is 1) with no bit 3 of +492 freezes S (`DCM2_g_node::set_fixed_state(S, 1, 5)`).
    /// 3. Each control point (slot 33 of the node data, `control_point(i)`) that is in no set and has no bit 5 of the
    ///    flag word +488 goes into S, and `own` becomes `false`. A control point in S with `own` changes nothing.
    /// 4. If `own` is `true`, the conic is complete. Else `update_contains_fixed` and slot 92 of S
    ///    ([`Self::set_initialise_after_constraints`]), the bond walk ([`Self::prune_conic_set_bonds`]), and the
    ///    internal equal derivatives ([`Self::conic_equal_derivatives_in_set`]).
    /// 5. If the status of g (`DCM2_s_node::status`) is 2, slot 29 of S (`set_status(2, false)`) gives S the same
    ///    status. The manager globals +352 (a geometry positions cache, slot 320 of S) is null in the port.
    ///
    /// # Panics
    ///
    /// For a scalable conic with no set (`DCM2_scalable_set_g_node`, 0x2b8 bytes), for a control point in a different
    /// set or with the bit 5 of +488 (a `DCM2_clone_g_node` and `replace_control_point`), and for a conic with fixed
    /// offsets (`gather_offset_tree`, 0x76aa90): task C.1et.
    fn process_rigid_stack(&mut self, stack: &[Id<GNode>], list: Id<NodeList<GNode>>, scalable: bool) {
        self.assert_no_positions_cache("slot 320 of process_rigid_stack");
        for &g in stack.iter().rev() {
            let (set, mut own) = match self.my_set(g) {
                Some(set) => (set, true),
                None => {
                    assert!(
                        !scalable,
                        "the DCM2_scalable_set_g_node of a scalable conic in process_rigid_stack (0x310a90) comes with \
                         task C.1et"
                    );
                    let p = self.partition_of(g);
                    let set = self.new_internal_set(list);
                    self.partitions[p].global_data.sets += 1;
                    self.initialise_g_node(p, set);
                    self.add_to_set(g, set);
                    (set, false)
                }
            };
            if self.g_nodes[g].fixed == FixedState::FROZEN && self.g_nodes[g].flags_492 & UNMOVABLE_IF_FIXED == 0 {
                self.set_fixed_state(set, FixedState::FROZEN, 5);
            }
            let mut unchanged = true;
            for i in 0..self.conic(g).n_points() {
                let Some(cp) = self.conic(g).control_nodes.get(i).copied().flatten() else {
                    continue;
                };
                let other = self.my_set(cp);
                if other.is_none() && self.g_nodes[cp].flags & G_FLAG_CLONE == 0 {
                    unchanged = false;
                    self.add_to_set(cp, set);
                    continue;
                }
                assert!(
                    own && other == Some(set),
                    "the DCM2_clone_g_node of a control point in a different set in process_rigid_stack (0x310a90) \
                     comes with task C.1et"
                );
            }
            own &= unchanged;
            if own {
                continue;
            }
            assert!(
                !self.fixed_offsets_of(g),
                "gather_offset_tree (0x76aa90) of a conic with fixed offsets in process_rigid_stack (0x310a90) comes \
                 with task C.1et"
            );
            self.set_initialise_after_constraints(set);
            self.prune_conic_set_bonds(g);
            self.conic_equal_derivatives_in_set(g);
            if self.s_status(g) == 2 {
                self.set_g_status(set, 2);
            }
        }
    }

    /// The bond walk of `process_rigid_stack` (0x310a90) for the conic `g`. O(b + n) in the bonds and the control
    /// points.
    ///
    /// The bonds of g (+168) whose d node has no bit 0 of +296 and does not have the type 71 go on a stack from the
    /// head, and the walk takes them from the top. The walk runs in the apply state 0 (`DCM2_apply_transforms`).
    /// Before the first bond, a `DCM2_auto_reset_flag` marks each control point (slot 33). For a bond to a marked node,
    /// its d node D with no dimension type (`DCM2_v_node::a_dimension`), a status that is not 14, and no bit 0x20 or
    /// 0x40 of +296 goes:
    ///
    /// - A PARAMETER_VALUE (46) has a p node (`DCM2_g_node::parameter_node` of its first end): the d node of the bond
    ///   of the p node (+112) is C, the COINCIDENT of the fixed parameter.
    /// - With t nodes, a D that is a system d node (slot 129) and not a DEPENDENCE (the types 15 and 24) gets the bit
    ///   1 of +296, and the walk goes to the next bond.
    /// - Else [`Self::prune_conic_in_set`] of D, and then of C.
    fn prune_conic_set_bonds(&mut self, g: Id<GNode>) {
        let bonds: Vec<Id<Bond>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| {
                let node = &self.d_nodes[self.bonds[h].d_node];
                node.flags & D_BIT_0 == 0 && node.kind.0 != 71
            })
            .collect();
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let flagged: HashSet<Id<GNode>> = self.conic(g).control_nodes.iter().copied().flatten().collect();
        let p = self.partition_of(g);
        for &h in bonds.iter().rev() {
            if !flagged.contains(&self.other_node(h)) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if crate::numeric::cache::a_dimension(node.kind) || self.d_status(d) == PRUNED {
                continue;
            }
            // With t nodes (the decompiled lines 525 thru 541), a system d node (slot 129) that is not a DEPENDENCE
            // (15 or 24) gets the bit 1 of +296 and no prune.
            if self.use_t_nodes(p) && !matches!(self.d_nodes[d].kind.0, 15 | 24) && self.d_system(d) {
                self.d_nodes[d].flags |= 2;
                continue;
            }
            if self.d_nodes[d].flags & D_PARAMETER_BITS != 0 {
                continue;
            }
            let coincident = (self.d_nodes[d].kind == ConstraintKind::PARAMETER_VALUE)
                .then(|| self.parameter_node_of_value(d))
                .flatten()
                .map(|pn| self.bonds[self.p_nodes.nodes[pn].bond].d_node);
            self.prune_conic_in_set(d);
            if let Some(c) = coincident {
                self.prune_conic_in_set(c);
            }
        }
        self.globals.apply_state = saved;
    }

    /// The static `prune(D)` (0x307cc0) of the conic file. O(1).
    ///
    /// Slot 276 (`constraint_solvability_state(1, 1, false)`) gives the state s. The bond members 1 make the computer
    /// hold only the two ends ([`Self::computer_solvability_state`] with `all_members` `false`), and the graph is 1.
    ///
    /// - 2: the status 4 (slot 29). A d node of a between-fixed type (`DCM2_between_fixed_type`, 0x540dc0) that is
    ///   satisfied (slot 107 with 0, 0, 0) stays active. Else it becomes passive (`make_passive`).
    /// - 1: the status 4, and the d node becomes passive.
    /// - 4: no change.
    /// - 0, 3, and each other state: the status 14, and the d node becomes passive.
    ///
    /// Each state that is not 4 sets the bit 1 of +296.
    ///
    /// # Panics
    ///
    /// For a star d node and an EQUAL_PARAMETER d node: their slot 276 with the bond members 1 comes with task C.1et.
    fn prune_conic_in_set(&mut self, d: Id<DNode>) {
        let state = if self.var_para_pnode(d).is_some() {
            4
        } else {
            assert!(
                self.star_of_d(d).is_none() && !self.p_nodes.equal_parameters.contains_key(&d),
                "slot 276 of a star or an EQUAL_PARAMETER d node in the prune (0x307cc0) of process_rigid_stack comes \
                 with task C.1et"
            );
            let handler = matches!(
                self.d_nodes[d].equal,
                Some(super::equal_distance::EqualLink::Parameter { .. })
            );
            if handler {
                4
            } else {
                self.computer_solvability_state(d, None, &[], 1, false)
            }
        };
        match state {
            4 => return,
            2 => {
                self.set_d_status(d, BETWEEN_FIXED);
                let kind = self.d_nodes[d].kind.0;
                let between = u32::try_from(kind).is_ok_and(|t| t <= 45 && (BETWEEN_FIXED_TYPES >> t) & 1 != 0);
                if !(between && self.d_node_satisfied(d)) {
                    self.make_passive(d);
                }
            }
            1 => {
                self.set_d_status(d, BETWEEN_FIXED);
                self.make_passive(d);
            }
            _ => {
                self.set_d_status(d, PRUNED);
                self.make_passive(d);
            }
        }
        self.d_nodes[d].flags |= D_PRUNED;
    }

    /// The internal equal derivatives of `process_rigid_stack` (0x310a90) of the conic `g`: each bond of g whose d
    /// node is an internal equal derivative goes on a stack. A d node with an active first bond (+52 is not 1) and the
    /// bit 0x20 of +296 compares the derivatives of the two ends. O(b) in the bonds.
    ///
    /// # Panics
    ///
    /// For such a d node: the compare of the derivatives (`equal_derivative_handler::other` and slot 61 of the conic)
    /// comes with task C.1et.
    fn conic_equal_derivatives_in_set(&self, g: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !self.an_internal_equal_derivative(d) {
                continue;
            }
            let first = self.d_nodes[d].bonds[0];
            assert!(
                self.bonds[first].passive || self.d_nodes[d].flags & D_FIXED_PARAMETER == 0,
                "the compare of the derivatives of an internal equal derivative with a fixed parameter in \
                 process_rigid_stack (0x310a90) comes with task C.1et"
            );
        }
    }

    /// `DCM2_conic_g_node_data::process_conic(a1, D)` (0x3103f0) of the conic `g`. O(n) in the control points.
    ///
    /// 1. The rho variable ([`Self::new_rho_variable`]) at the head of `a1`, and the DEPENDENCE between the conic and
    ///    the variable at the head of `d` (the d node constructor, `just_constructed`, and slot 51 `initialise(0, 1,
    ///    0)`). The original then sets the bit 0x200 of the flag word +228, which only the constraint loops read.
    /// 2. A conic with a fixed rho gets slot 58 (`prune(14)`) of that DEPENDENCE and the fixed state 0 (reason 5) of
    ///    the variable: a rigid conic, and a fixed conic. A conic of the type `FIXED_RHO_BEZIER` or a fixed parabola
    ///    that is not fixed gets only the fixed state of the variable. A flexible conic of the other types gets no
    ///    change.
    /// 3. [`Self::prune_occ_r_nodes`] (0x30c510) and [`Self::make_r_node_equations`] (0x30ccd0) act on the active r
    ///    nodes of the conic (+176) of the type 35 (`DCM_CONIC_RHO`).
    /// 4. For each control point: a control vector gets an internal point g node ([`Self::new_control_point`]). Then the
    ///    DEPENDENCE between the conic and the point at the head of `d`, as in step 1.
    /// 5. `internal_refresh(true)` ([`Self::conic_internal_refresh`]), `add_implied_control_point_cois`
    ///    ([`Self::add_conic_control_point_cois`]), `create_parametric_dependence_bonds` (0x30f850, a conic that is
    ///    the dependee of a curve), `store_in_cache` of the geometry (no effect in the port), and `has_concentric`
    ///    (a CONCENTRIC on the conic sets the byte +520 of the conic).
    ///
    /// # Panics
    ///
    /// For a scalable conic, a conic in a set, the dependents of `create_parametric_dependence_bonds`, and a
    /// CONCENTRIC on the conic (task C.1et), and for the panics of [`Self::make_r_node_equation`].
    fn process_conic(&mut self, g: Id<GNode>, a1: Id<NodeList<GNode>>, d: Id<NodeList<DNode>>) {
        let rho = self.conic(g).rho();
        let v = self.new_rho_variable(g, rho, a1);
        self.conic_mut(g).rho_variable = Some(v);
        let dependence = self.make_unpruned_constraint(g, v, ConstraintKind::DEPENDENCE, d);
        let conic = self.conic(g);
        let (rigidity, kind, shape) = (conic.rigidity, conic.kind(), conic.shape());
        assert!(
            rigidity != SCALABLE,
            "process_conic (0x3103f0) of a scalable conic comes with task C.1et"
        );
        let fixed = self.g_nodes[g].fixed == FixedState::FIXED;
        let fixed_rho = kind == FIXED_RHO_BEZIER || (kind == FIXED_SHAPE_BEZIER && shape == PARABOLA);
        if rigidity == RIGID || fixed {
            self.prune_without_t_nodes(dependence, NodeStatus::Pruned);
            self.set_fixed_state(v, FixedState::FIXED, 5);
        } else if fixed_rho {
            self.set_fixed_state(v, FixedState::FIXED, 5);
        }
        // The two functions act only on an r node of the type 35. A conic circular r node (the type 37) changes nothing
        // in them.
        self.prune_occ_r_nodes(g);
        self.make_r_node_equations(g);
        let n = self.conic(g).n_points();
        for i in 0..n {
            let cp = match self.conic(g).control_nodes.get(i).copied().flatten() {
                Some(cp) => cp,
                None => self.new_control_point(g, i, a1),
            };
            self.make_unpruned_constraint(g, cp, ConstraintKind::DEPENDENCE, d);
        }
        self.conic_internal_refresh(g);
        self.add_conic_control_point_cois(g, d);
        let dependee = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let node = &self.d_nodes[self.bonds[h].d_node];
                matches!(node.kind.0, 15 | 24) && self.bonds[node.bonds[0]].g_node != g
            });
        assert!(
            !dependee,
            "create_parametric_dependence_bonds (0x30f850) of a conic with a dependent comes with task C.1et"
        );
        let concentric = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::CONCENTRIC);
        assert!(
            !concentric,
            "has_concentric in process_conic (0x3103f0) of a conic with a CONCENTRIC comes with task C.1et"
        );
    }

    /// `stack_active_r_nodes(list, stack)` (0x308400) of the conic `g`: the r nodes of the active radius bonds (the
    /// list +176 from the head, the active count +16), in the sequence of the pushes. The callers walk the stack from
    /// the top, thus in the reverse sequence. O(r) in the radius bonds.
    fn active_r_nodes(&self, g: Id<GNode>) -> Vec<Id<RNode>> {
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return Vec::new();
        };
        let n = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(n)
            .map(|h| self.radius_bonds[h].r_node)
            .collect()
    }

    /// Slot 58 of a plain r node: `DCM2_r_node::prune(st)` (0x942a40): `DCM2_hr_node::passify` of its radius bond,
    /// then slot 29 with the status 11 (`mov esi, 0Bh`, whatever the argument). O(1).
    pub(crate) fn prune_r_node(&mut self, r: Id<RNode>) {
        self.passify_radius_bond(self.r_nodes[r].bond);
        self.set_r_status(r, R_PRUNED);
    }

    /// `DCM2_conic_g_node_data::prune_occ_r_nodes()` (0x30c510) of the conic `g`. O(r) in the radius bonds.
    ///
    /// The loop takes the r nodes of [`Self::active_r_nodes`] from the top of the stack. A fixed rho variable (+140 is
    /// 0) gives the known value (`DCM2_variable_g_node::value`) and the flag `rigid`. Each r node of the type 35
    /// (`DCM_CONIC_RHO`) with no variable (+128) then goes:
    ///
    /// - With no known value: its value (slot 95, `solved_value`) becomes the known value, the r node becomes the first
    ///   r node, and `rigid` becomes its rigidity (bit 0 of +232).
    /// - With `rigid`, a rigid r node, and |known − value| not more than A (the manager globals +96; `comisd` with
    ///   `ja`, thus a NaN prunes): slot 58 ([`Self::prune_r_node`]).
    /// - Else: slot 29 (`set_status(2, false)`) of the first r node, of the r node, and of the conic.
    fn prune_occ_r_nodes(&mut self, g: Id<GNode>) {
        let stack = self.active_r_nodes(g);
        let v = self
            .conic(g)
            .rho_variable
            .expect("process_conic makes the rho variable before prune_occ_r_nodes");
        let (mut known, mut rigid) = if self.g_nodes[v].fixed == FixedState::FIXED {
            (Some(self.rho_value(v)), true)
        } else {
            (None, false)
        };
        let mut first = None;
        let angular = self.globals.resolutions.angular;
        for &r in stack.iter().rev() {
            let node = &self.r_nodes[r];
            if node.kind != ConstraintKind::CONIC_RHO || node.variable.is_some() {
                continue;
            }
            let Some(value) = known else {
                known = Some(self.r_solved_value(r));
                first = Some(r);
                rigid = self.r_nodes[r].rigid;
                continue;
            };
            if rigid && self.r_nodes[r].rigid && crate::branch::jbe((value - self.r_solved_value(r)).abs(), angular) {
                self.prune_r_node(r);
                continue;
            }
            if let Some(f) = first {
                self.set_r_status(f, NOT_RESOLVABLE);
            }
            self.set_r_status(r, NOT_RESOLVABLE);
            self.set_g_status(g, NOT_RESOLVABLE);
        }
    }

    /// `DCM2_conic_g_node_data::make_r_node_equations()` (0x30ccd0) of the conic `g`: each r node of
    /// [`Self::active_r_nodes`], from the top of the stack, with the type 35 and an internal status other than 2 gets
    /// [`Self::make_r_node_equation`]. O(r) in the radius bonds.
    fn make_r_node_equations(&mut self, g: Id<GNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        for r in self.active_r_nodes(g).into_iter().rev() {
            if self.r_nodes[r].kind == ConstraintKind::CONIC_RHO && self.r_nodes[r].s_status[k] != NOT_RESOLVABLE {
                self.make_r_node_equation(g, r);
            }
        }
    }

    /// `DCM2_conic_g_node_data::make_r_node_equation(r)` (0x30c740) of the conic `g`: the rho equation of the r node
    /// `r` of the type 35. O(1).
    ///
    /// 1. The equation `DCM2_linear_equation(0.0, mg)` (0x45d0d0, the flag word 1) with the vtable of
    ///    `DCM2_conic_rho_equation` (0xd8f8d0): +56 is the dimension data of `r` (slot 40) and +48 is the value of `r`
    ///    (slot 95). Its `value` (0x45ca20) reads the dimension data, thus the constant of the port is that value, with
    ///    no offset.
    /// 2. The e node constructor `DCM2_e_node(E, value, equation, mg, gd)` (0x459690, which does not read the value) at
    ///    the head of the system e node list E (+200) of the partition, and +280 = `r`.
    /// 3. `DCM2_variable_g_node::add_reference(e, −1.0)` (0xb7c030) of the rho variable (node data +40): a cf node with
    ///    the fixed coefficient −1 at the head of the cf list of the variable and on the stack of `e`.
    /// 4. A rigid `r` (bit 0 of +232) gets slot 5 of the equation (`make_explicitly_rigid`, 0x45c8b0): the type 0
    ///    becomes 3.
    /// 5. Slot 51 of `e` (`initialise(0, 1, 0)`), slot 58 of `r` ([`Self::prune_r_node`]), and a
    ///    `DCM2_constraint_loop` "make_r_node_equation" if `collect_constraint_loops(2)` is true.
    ///
    /// # Panics
    ///
    /// For an r node with a variable (+128, `DCM_add_vr`), whose equation has the variable at the coefficient 1, for
    /// the rigid flag of a rigid r node (`i_am_rigid`, 0x45a820), and for the constraint loop of step 5: task C.1et.
    fn make_r_node_equation(&mut self, g: Id<GNode>, r: Id<RNode>) {
        assert!(
            self.r_nodes[r].variable.is_none(),
            "make_r_node_equation (0x30c740) of a conic rho r node with a variable comes with task C.1et"
        );
        assert!(
            !self.r_nodes[r].rigid,
            "the rigid flag (i_am_rigid, 0x45a820) of the explicitly rigid rho equation of make_r_node_equation \
             (0x30c740) comes with task C.1et"
        );
        let p = self.partition_of(g);
        let value = self.r_solved_value(r);
        let list = self.system_equation_list(p);
        let e = self.insert_e_node_into(
            list,
            Equation {
                kind: EType::LINEAR,
                flags: 1,
                offset: 0.0,
                app: AppPtr::NULL,
                constant: value,
                bounds: Bounds::default(),
            },
        );
        let v = self
            .conic(g)
            .rho_variable
            .expect("process_conic makes the rho variable before make_r_node_equations");
        self.e_nodes[e].terms.insert(
            0,
            Term {
                variable: v,
                app: AppPtr::NULL,
                value: -1.0,
                offset: 0.0,
                fixed: true,
                passive: false,
                component: None,
                cf_stamp: 0,
            },
        );
        self.initialise_rho_e_node(e);
        self.prune_r_node(r);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the DCM2_constraint_loop \"make_r_node_equation\" of make_r_node_equation (0x30c740) comes with task C.1et"
        );
    }

    /// Slot 51 of a rho e node (`DCM2_e_node::initialise(0, 1, 0)`, 0x45bcf0): the dword +272 becomes 0,
    /// `DCM2_v_node::activate(1)`, each cf node of the stack becomes active, then the status steps of
    /// `DCM2_v_node::initialise` (0xb85c00). `set_rigid_flag(i_am_rigid())` gives `false` for an equation that is not
    /// explicitly rigid, as in [`Self::update_e_cache`]. O(t) in the terms.
    fn initialise_rho_e_node(&mut self, e: Id<ENode>) {
        for index in 0..self.e_nodes[e].terms.len() {
            self.set_term_cf_passive(e, index, false);
        }
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        let node = &mut self.e_nodes[e];
        node.fully_incremental = false;
        node.stored_status = [node.s_status[k]; 2];
        node.s_status = [UNRESOLVED; 3];
        if iteration == 1 {
            node.previous_status = [node.status; 2];
        }
    }

    /// `DCM2_idimension_system::process_conic_circular()` (0x30a0e0), step 17 of `pre_process_constraints`, on the
    /// partition `p`. O(r) in the r nodes, plus the callees.
    ///
    /// Each r node of the radius list (+160), from the head, whose radius bond (+120) is active (+52 is not 1) and
    /// whose slot 154 (`conic_circular_r_node`) is not null (only a `DCM2_conic_circular_r_node` gives itself, 0x9447a0)
    /// gets [`Self::pre_process_circular`]. The original reads the head of the list again after each call; the call
    /// does not change the list, thus the walk of the snapshot gives the same r nodes. A call sets the flag of the
    /// `debug_plot` "processed conic circular", which has no effect.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::pre_process_circular`].
    pub(crate) fn process_conic_circular(&mut self, p: Id<Partition>) {
        let Some(radii) = self.partitions[p].radii else {
            return;
        };
        for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
            let node = &self.r_nodes[r];
            if self.radius_bonds[node.bond].passive || node.conic_circular.is_none() {
                continue;
            }
            self.pre_process_circular(r);
        }
    }

    /// `DCM2_conic_circular_r_node::pre_process_circular()` (0x944070) of the r node `r` on the conic g (the node of
    /// the list of its radius bond). O(b) in the radius bonds of g.
    ///
    /// 1. A conic of a type that is not 0 (`can_be_circular`, 0x30cdf0: `conic_type` of "app-con", +616) cannot be a
    ///    circle: slot 29 of `r` and slot 29 of g get the status 2 (`NOT_RESOLVABLE`), and the function ends.
    /// 2. A conic that is already circular (`circular`, 0x30d760: the byte +25 of the curve of "app-con") takes the
    ///    internal nodes (+256 and +264) of the first r node of the radius bonds of g (+176, from the head) that has an
    ///    e node (+256). Then step 4.
    /// 3. Else `set_circular(true)` (0x30d730) on the curve of "app-con". A rigid conic (+36 is 0), a scalable conic
    ///    (+36 is 1), a fixed conic (+140 is 0), and a conic in a set (`my_set(false)`) go to step 4. Each other conic
    ///    gets the internal MIDPOINT d node of the control points 0 and 2 with the control point 1 (+264), and the e
    ///    node of the `DCM2_conic_circular_rho_equation` in the system e node list (+200), with the rho variable and
    ///    the three control points as its terms (+256).
    /// 4. `DCM2_hr_node::passify` of the radius bond of `r`, and slot 29 of `r` with the status 14 (`PRUNED`).
    ///
    /// # Panics
    ///
    /// For the internal nodes of step 3: the MIDPOINT d node and the rho equation in the solve (the e node
    /// `DCM2_conic_circular_rho_equation` and its row `DCM2_conic_circular_rho_equation_row`) come with task C.1et.
    fn pre_process_circular(&mut self, r: Id<super::nodes::RNode>) {
        let g = self.radius_bond_owner(r);
        if self.conic(g).kind() != 0 {
            self.set_r_status(r, NOT_RESOLVABLE);
            self.set_g_status(g, NOT_RESOLVABLE);
            return;
        }
        if self.conic(g).app.curve.circular {
            let bonds = self.g_nodes[g]
                .radius_bonds
                .map(|list| nodes_of(&self.radius_bonds, &self.radius_bond_lists, list))
                .unwrap_or_default();
            for h in bonds {
                // Slot 154 of a plain r node gives null, and the original then reads +256 of null.
                let other = self.r_nodes[self.radius_bonds[h].r_node]
                    .conic_circular
                    .expect("pre_process_circular (0x944070) reads +256 of the slot 154 of a plain r node (null)");
                if other.equation.is_some() {
                    self.r_nodes[r].conic_circular = Some(other);
                    break;
                }
            }
        } else {
            self.conic_mut(g).app.curve.set_circular(true);
            let rigidity = self.conic(g).rigidity;
            let movable = self.g_nodes[g].fixed != FixedState::FIXED && self.my_set(g).is_none();
            assert!(
                rigidity == RIGID || rigidity == SCALABLE || !movable,
                "the internal MIDPOINT and the DCM2_conic_circular_rho_equation of pre_process_circular (0x944070) come \
                 with task C.1et"
            );
        }
        self.passify_radius_bond(self.r_nodes[r].bond);
        self.set_r_status(r, PRUNED);
    }

    /// `DCM2_conic_circular_r_node::satisfied(option, i, b)` (slot 107, 0x93e770) of the r node on the conic `g`:
    /// `DCM2_conic_g_node_data::valid_circle` (0x30a630), which is slot 167 of the geometry, `DCM2_conic::valid_circle`
    /// (0x305d00). The arguments of slot 107 have no effect. O(1).
    ///
    /// L and A are the linear and the angular resolutions (the manager globals +88 and +96).
    ///
    /// - With the bits 0x780 of the valid mask of "app-con" (`valid_information`, +680), the result is
    ///   `sqrt(A + A) > e`, with e the eccentricity of "app-con" (+640).
    /// - Else P0, P1, and P2 are the control points of the selected cache (+720, or "app-con"), each with
    ///   `apply_transform_to` in an apply state that is not 0. The result is `true` if the three points collapse to a
    ///   point (`DCM2_collapsed_to_point(P0, P1, P2, L)`, 0x8e9500), or if L > |P2 − P0|. Else the result is
    ///   `DCM2_colinear_points(P0, P1, P2, L, A)` (0x8e95b0).
    ///
    /// # Panics
    ///
    /// For a split copy of a conic: `DCM2_copy_geometry::valid_circle` (0x306eb0) asks its original (task C.1et).
    pub(crate) fn conic_valid_circle(&self, g: Id<GNode>) -> bool {
        assert!(
            self.geometry(g).original.is_none(),
            "DCM2_copy_geometry::valid_circle (0x306eb0) of a split copy of a conic comes with task C.1et"
        );
        let r = &self.globals.resolutions;
        let (linear, angular) = (r.linear, r.angular);
        let conic = self.conic(g);
        if conic.app.valid & 0x780 == 0x780 {
            return d3u::maths::sqrt(angular + angular) > conic.app.eccentricity;
        }
        let bond = self.bond_geometry(g);
        let ctx = self.bond_globals().view;
        let point = |i: usize| {
            let p = conic.active().curve.conic_control_point(i);
            if ctx.state.0 == 0 {
                p
            } else {
                bond.apply_transform_to(p, &ctx)
            }
        };
        let (p0, p1, p2) = (point(0), point(1), point(2));
        if crate::model::conic::collapsed_to_point(p0, p1, p2, linear) {
            return true;
        }
        if linear > (p2 - p0).length() {
            return true;
        }
        crate::model::conic::colinear_points(p0, p1, p2, linear, angular)
    }

    /// `DCM2_conic_g_node_data::null_system_pointers()` (0x308ea0) of the conic `g`, from `clean_up_nodes`: each
    /// control g node becomes its original (slot 62), or null if the original is a system node (slot 55 with `true`):
    /// the internal point of a control vector. O(n) in the control points.
    ///
    /// The port can erase the internal point before the conic in the same walk, thus a node that is not in the arena
    /// also becomes null.
    pub(crate) fn conic_null_system_pointers(&mut self, g: Id<GNode>) {
        let nodes = self.conic(g).control_nodes.clone();
        let cleaned = nodes
            .into_iter()
            .map(|cp| {
                let cp = cp.filter(|&cp| self.g_nodes.contains(cp))?;
                let original = self.split_original(cp);
                (!self.system_node(original)).then_some(original)
            })
            .collect();
        self.conic_mut(g).control_nodes = cleaned;
    }

    /// The constructors `DCM2_variable(null, g2, mg, 1)` and `DCM2_rho_variable_g_node(g, var, list, gd, mg)`
    /// (0x92cd90) of `process_conic`: the internal g node of the type 13 at the head of `list`, with the freedoms
    /// (+136) 1, the kind (+556) 3, and the creation number of the manager. Then `initialise_value(rho)`, slot 29
    /// (`set_status(UNRESOLVED, false)`), and slot 33 (`copy_status_to_computing_slots`). O(1).
    fn new_rho_variable(&mut self, g: Id<GNode>, rho: f64, list: Id<NodeList<GNode>>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NUMBER, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let v = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, v, Some(list), None);
        self.g_nodes[v].freedoms = 1;
        self.g_nodes[v].rho_variable = Some(Box::new(RhoVariable {
            conic: g,
            start: rho,
            transforms: [0.0; 5],
            kind: RHO_KIND,
            undo_for_dynamic: true,
        }));
        self.set_variable_creation_number(v);
        self.set_g_status(v, UNRESOLVED);
        let node = &mut self.g_nodes[v];
        let k = super::edit::status_slot(self.globals.apply_state.0);
        node.s_status = [node.s_status[k]; 3];
        v
    }

    /// The internal point of the control vector `i` of the conic `g` in `process_conic` (0x3103f0): a `DCM2_point` at
    /// slot 159 (`conic_control_point(i, false)`), the g node of the type 0 at the head of `list` (internal), slot
    /// 194 (`initialise`), the identity class (+144) of the partition counter +2508 plus 1, and the entry `i` of the
    /// control g nodes. O(1).
    ///
    /// The constructor `DCM2_g_node(ap, list, 0, ...)` (0x5e4ee0) gets the `DCM2_point` as its application pointer,
    /// thus `make_geometry_data` (0x5e4750) gives the point the next creation number (`set_creation_number`, 0x5e46c0).
    /// `gdb` measured `cb_conic_update`: the three control points of the conic get the numbers 5, 6, and 7, after the
    /// number 4 of the rho variable.
    fn new_control_point(&mut self, g: Id<GNode>, i: usize, list: Id<NodeList<GNode>>) -> Id<GNode> {
        let position = self.conic(g).active().curve.conic_control_point(i);
        let mut geometry = Geometry::new(GeometryKind::POINT, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Point { position });
        let bonds = self.bond_lists.insert(NodeList::new());
        let cp = self.insert_g_node(geometry, bonds);
        self.set_creation_number(cp);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, cp, Some(list), None);
        let p = self.partition_of(g);
        self.initialise_g_node(p, cp);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        self.g_nodes[cp].identity_class = plan.identity_count;
        self.conic_mut(g).control_nodes[i] = Some(cp);
        cp
    }

    /// `DCM2_conic_g_node_data::internal_refresh(true)` (0x30c3b0) of the conic `g`: the rho of the variable (slot 155,
    /// `set_bezier_rho`), and the value of each control g node (slot 169, `value(true)`) into the curve (slot 160).
    /// Then slot 161 ([`Self::update_conic_geometry`]). O(n) in the control points.
    ///
    /// # Panics
    ///
    /// For a conic in a scalable set (`find_child_in_given_set`, task B.5).
    pub(crate) fn conic_internal_refresh(&mut self, g: Id<GNode>) {
        if let Some(v) = self.conic(g).rho_variable {
            let value = self.rho_value(v);
            let relative = self.globals.resolutions.relative;
            self.conic_mut(g).set_bezier_rho(value, relative);
        }
        let nodes = self.conic(g).control_nodes.clone();
        for (i, cp) in nodes.into_iter().enumerate() {
            let Some(cp) = cp else { continue };
            let p = self.conic_control_value(cp);
            self.conic_mut(g).active_mut().curve.set_control_point(i, p);
        }
        self.update_conic_geometry(g);
    }

    /// `DCM2_conic_g_node_data::apply_shape_change(a1, type, a3, a4)` (slot 21 of the node data, 0x3094a0) of the conic
    /// `g` with the argument `a3`. The result is `true`. O(n) in the control points.
    ///
    /// 1. `should_be_regenerated` (slot 18, inline): a rigid conic, a fixed conic (+140 is 0), a conic with fixed
    ///    offsets, and a conic with a regenerated parametric in the split family of its original
    ///    (`relative_has_dependees`, 0x308170, [`Self::relative_has_dependees`]) change nothing.
    /// 2. The rho variable (node data +40) gives its value (`DCM2_variable::value(true)`) to slot 155
    ///    (`set_bezier_rho`).
    /// 3. Each control g node that is not null gives its position (slot 169, `value(true)`: the cached point with the
    ///    transform of the apply state) to slot 160 (`conic_update_control_point`).
    /// 4. Slot 161 ([`Self::update_conic_geometry`]). A conic that is not its own original (slot 62, a split child)
    ///    also gets slot 45 (`update_cache(false, true, true, 0)`, [`Self::update_g_cache`]).
    /// 5. With `a3`: `gather_offset_tree(stack, true, false)` gives `g` only (no offset), and each fixed p node (+248
    ///    is 0) of the p node list of `g`, from the head, gets [`Self::update_locked_hp`].
    ///
    /// # Panics
    ///
    /// For the stops of the called functions.
    pub(crate) fn conic_apply_shape_change(&mut self, g: Id<GNode>, a3: bool) -> bool {
        if self.conic(g).rigidity == RIGID || self.g_nodes[g].fixed == FixedState::FIXED {
            return true;
        }
        // `relative_has_dependees` of a conic (0x308170) is the same code as the function of a spline (0x988c30).
        if self.relative_has_dependees(g) {
            return true;
        }
        if let Some(v) = self.conic(g).rho_variable {
            let value = self.rho_value(v);
            let relative = self.globals.resolutions.relative;
            self.conic_mut(g).set_bezier_rho(value, relative);
        }
        let nodes = self.conic(g).control_nodes.clone();
        for (i, cp) in nodes.into_iter().enumerate() {
            let Some(cp) = cp else { continue };
            let p = self.conic_control_value(cp);
            self.conic_mut(g).active_mut().curve.set_control_point(i, p);
        }
        self.update_conic_geometry(g);
        if self.split_original(g) != g {
            // Slot 45 of a conic that is not its own original: `update_cache(false, true, true, 0)`.
            self.update_g_cache(g, true, 0);
        }
        if a3 && let Some(&list) = self.p_nodes.by_g.get(&g) {
            for p in nodes_of(&self.p_nodes.nodes, &self.p_nodes.lists, list) {
                if self.p_nodes.nodes[p].fixed == FixedState::FIXED {
                    self.update_locked_hp(p);
                }
            }
        }
        true
    }

    /// `DCM2_conic_g_node_data::update_rigid()` (0x30ee30) of the conic `g`. O(n) in the control points.
    ///
    /// A system node (slot 55, `system(true)`), a conic in no set (`my_set(false)`), and a conic in a set of a type
    /// that is not 10 change nothing. The manager globals byte +33 (the PGM path) is 0 in the port. For each control
    /// point i with a g node (slot 33): c is the control point i of the curve (slot 159, `conic_control_point(i,
    /// false)`), and v the position of the g node (slot 50, `point_value(false)`: the cached point with no transform).
    /// If |v − c| is more than the linear resolution, the control point i of the curve becomes v (slot 160,
    /// `conic_update_control_point`). The function does not call slot 161 (`update_conic_geometry`).
    pub(crate) fn conic_update_rigid(&mut self, g: Id<GNode>) {
        if self.system_node(g) {
            return;
        }
        let Some(set) = self.my_set(g) else {
            return;
        };
        if self.geometry(set).kind.0 != 10 {
            return;
        }
        let linear = self.globals.resolutions.linear;
        for i in 0..self.conic(g).n_points() {
            let Some(cp) = self.conic(g).control_nodes.get(i).copied().flatten() else {
                continue;
            };
            let c = self.conic(g).active().curve.conic_control_point(i);
            let v = match self.cached_value(cp) {
                Some(GeometryValue::Point { position }) => position,
                other => panic!("the control g node of a conic has the cache {other:?}, not a point"),
            };
            if (v - c).length() > linear {
                self.conic_mut(g).active_mut().curve.set_control_point(i, v);
            }
        }
    }

    /// `DCM2_g_node::unacceptable_geometry_solution()` (slot 76, 0x5e8160) of the member `g` of a set. O(1).
    ///
    /// A node with no conic node data (slot 69 of the node data gives null) gives `false`. A conic gives
    /// `DCM2_conic_g_node_data::degenerate_conic(option 10390)` (0x30a610): slot 166 of the conic,
    /// `DCM2_con_2d::degenerate` (0x2ffbe0), which gives `false` for the value 0 of option 10390
    /// (`FAIL_DEGENERATE_CONICS`, the default).
    ///
    /// # Panics
    ///
    /// For a conic with a value of option 10390 that is not 0: the test of `DCM2_qc_bezier::degenerate_type` comes with
    /// task C.1et.
    pub(crate) fn unacceptable_geometry_solution(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind != GeometryKind::CONIC {
            return false;
        }
        assert!(
            self.globals.options.get(FAIL_DEGENERATE_CONICS) == 0,
            "DCM2_con_2d::degenerate (0x2ffbe0) of a conic with option 10390 comes with task C.1et"
        );
        false
    }

    /// `DCM2_rho_variable_g_node::set_value(value, a2, a3)` (slot 369, 0x92cc30): the value clamped to the limits of
    /// the rho of its conic (slot 157, `get_bezier_rho_limits`: +528 and +536), then `DCM2_scalar_freedom::set_value`
    /// (0x59a410) in the present state. The disassembly: `comisd lo, value` with `ja` gives lo, else `minsd(hi,
    /// value)`. O(1).
    pub(crate) fn rho_variable_set_value(&mut self, v: Id<GNode>, value: f64) {
        let conic = self.g_nodes[v]
            .rho_variable
            .as_deref()
            .expect("the g node is a rho variable")
            .conic;
        let (lo, hi) = self.conic(conic).rho_limits;
        let value = if lo > value {
            lo
        } else if hi < value {
            hi
        } else {
            value
        };
        let state = self.globals.apply_state;
        let rho = self.g_nodes[v]
            .rho_variable
            .as_deref_mut()
            .expect("the g node is a rho variable");
        crate::model::scalar_freedom::set_value(rho.start, &mut rho.transforms, state, value);
    }

    /// `DCM2_variable::value(true)` of the rho variable `v` in the apply state: refer to
    /// [`crate::model::scalar_freedom::value`]. O(1).
    pub(crate) fn rho_value(&self, v: Id<GNode>) -> f64 {
        let rho = self.g_nodes[v]
            .rho_variable
            .as_deref()
            .expect("the g node is a rho variable");
        crate::model::scalar_freedom::value(rho.start, &rho.transforms, self.globals.apply_state)
    }

    /// `DCM2_conic_g_node_data::add_implied_control_point_cois(D)` (0x310310) of the conic `g`: for a Bezier conic
    /// (slot 152, the byte "bezier" of "app-con"), `add_control_point_coi_if_required` (0x310170) of the control point
    /// 0 at the low limit (0) and of the last control point at the high limit (1). The extensions are off during the
    /// call (`DCM2_disable_parametric_extensions`). O(b) in the bonds of the control points.
    ///
    /// Each call makes a COINCIDENT between the conic and the point with a help point dimension of the type 6 on the
    /// conic at the parameter (`new_parameter`), at the head of `d`, with `just_constructed`, slot 51, and
    /// `make_fixed_parameter` of the bond on the conic ([`Self::make_fixed_bond_parameter`]: a t node with t nodes).
    /// With t nodes, a d node in a set (slot 263) gets the bit 1 of +296.
    ///
    /// # Panics
    ///
    /// For a point that is already coincident to the conic (`fixed_parameter_at`, task C.1et).
    fn add_conic_control_point_cois(&mut self, g: Id<GNode>, d: Id<NodeList<DNode>>) {
        if !self.conic(g).app.curve.bezier {
            return;
        }
        let n = self.conic(g).n_points();
        let limits = ParametricLimits {
            limited: true,
            hi: 1.0,
            lo: 0.0,
        };
        for (i, t) in [(0, limits.lo), (n - 1, limits.hi)] {
            let Some(cp) = self.conic(g).control_nodes.get(i).copied().flatten() else {
                continue;
            };
            assert!(
                !self.coincident_to(cp, g),
                "fixed_parameter_at in add_control_point_coi_if_required (0x310170) of a point coincident to the conic \
                 comes with task C.1et"
            );
            let tol = self.globals.resolutions.relative;
            let mut help = HelpParameter::new(false);
            help.new_parameter(t, limits, tol);
            let node = self.make_help_coincident(g, cp, help, d);
            let h = self.d_nodes[node].bonds[0];
            self.make_fixed_bond_parameter(h, 0);
            // Slot 263 (`within_set`), then the bit 1 of +296 with `use_t_nodes` of the partition of the d node.
            if self.within_set(node) && self.use_t_nodes(self.partition_of_d(node)) {
                self.d_nodes[node].flags |= 2;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::enums::DType;

    use super::super::conic::ConicInput;
    use super::super::conic::bits::{BEZIER_RHO, CP_G_NODES, CP_N, RIGIDITY, TYPE};
    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A flexible Bezier conic with the rho 0.35 on the points (0, 0), (1, 1), and (2, 0), and one r node of the type
    /// 35 for each value of `rho`, added in this order.
    fn conic_with_rho_r_nodes(rho: &[f64]) -> (System<TestApp>, Id<GNode>, Vec<Id<RNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]].into_iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(p));
        }
        for (i, &value) in rho.iter().enumerate() {
            app.dimensions.insert(20 + i, (DType::ConicRho, value));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let nodes: Vec<_> = (1..=3)
            .map(|i| Some(s.add_g(AppPtr::from_addr(i)).expect("a point")))
            .collect();
        let input = ConicInput {
            mask: TYPE | RIGIDITY | BEZIER_RHO | CP_N | CP_G_NODES,
            kind: 0,
            shape: 0,
            rigidity: 2,
            rho: 0.35,
            cp_n: 3,
            cp_g_nodes: Some(&nodes),
            cp_vectors: None,
        };
        let g = s.add_conic_g(AppPtr::from_addr(9), &input).node.expect("a conic");
        let r = (0..rho.len())
            .map(|i| s.add_r(AppPtr::from_addr(20 + i), g).expect("a conic rho r node"))
            .collect();
        (s, g, r)
    }

    /// `make_r_node_equation` (0x30c740) of one r node of the type 35 with no variable: the e node of the system e
    /// node list has the value of the r node as its constant and the rho variable at the fixed coefficient −1, and the
    /// r node is pruned (a passive radius bond and the status 11).
    #[test]
    fn one_rho_r_node_becomes_a_rho_equation() {
        let (mut s, g, r) = conic_with_rho_r_nodes(&[0.4]);
        let p = s.partition_of(g);
        let (unknown, system) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        s.process_conic(g, unknown, system);
        let e = s.system_e_nodes(p);
        assert_eq!(e.len(), 1);
        let node = &s.e_nodes[e[0]];
        assert_eq!(
            (node.equation.kind, node.equation.flags, node.equation.constant),
            (EType::LINEAR, 1, 0.4)
        );
        let v = s.conic(g).rho_variable.expect("the rho variable");
        assert_eq!(node.terms.len(), 1);
        assert_eq!(
            (node.terms[0].variable, node.terms[0].value, node.terms[0].fixed),
            (v, -1.0, true)
        );
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.r_nodes[r[0]].s_status[k], R_PRUNED);
        assert!(s.radius_bonds[s.r_nodes[r[0]].bond].passive);
        assert_eq!(s.n_active_cf(v), 1);
    }

    /// `prune_occ_r_nodes` (0x30c510) of two r nodes that are not rigid: the first r node from the top of the stack
    /// gives the value, and the second gives the status 2 to both and to the conic. Thus no rho equation follows.
    #[test]
    fn two_rho_r_nodes_that_are_not_rigid_are_not_resolvable() {
        let (mut s, g, r) = conic_with_rho_r_nodes(&[0.4, 0.45]);
        let p = s.partition_of(g);
        let (unknown, system) = (s.partitions[p].unknown, s.partitions[p].system_dimensions);
        s.process_conic(g, unknown, system);
        assert!(s.system_e_nodes(p).is_empty());
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(
            [s.r_nodes[r[0]].s_status[k], s.r_nodes[r[1]].s_status[k]],
            [NOT_RESOLVABLE; 2]
        );
        assert_eq!(s.g_nodes[g].s_status[k], NOT_RESOLVABLE);
    }

    /// `DCM2_conic::valid_circle` (0x305d00): with the valid bits 0x780, the eccentricity decides (sqrt(2A) > e). Else
    /// the three control points (0, 0), (1, 1), and (2, 0) are not a line, and three points in a line are valid.
    #[test]
    fn valid_circle_reads_the_eccentricity_or_the_control_points() {
        let (mut s, g, _) = conic_with_rho_r_nodes(&[]);
        s.conic_mut(g).app.valid = 0x780;
        s.conic_mut(g).app.eccentricity = 0.0;
        assert!(s.conic_valid_circle(g));
        s.conic_mut(g).app.eccentricity = 1.0;
        assert!(!s.conic_valid_circle(g));
        s.conic_mut(g).app.valid = 0;
        assert!(!s.conic_valid_circle(g));
        s.conic_mut(g)
            .active_mut()
            .curve
            .set_control_point(1, d3u::geom::Vec2::new(1.0, 0.0));
        assert!(s.conic_valid_circle(g));
    }

    /// With t nodes, the COINCIDENT of each end control point of a fixed Bezier conic gets a fixed t node on its bond
    /// (measured with `gdb` in the feat session of the seed 193: the status 0 of the types tables, a fixed conic, and
    /// slot 86), with a t star, the parametric end 0, and the next identity class.
    #[test]
    fn with_t_nodes_a_control_point_coincident_gets_a_fixed_t_node() {
        let (mut s, g, _) = conic_with_rho_r_nodes(&[]);
        assert!(s.conic(g).app.curve.bezier);
        s.fix(g);
        s.globals.backdoor.create_t_nodes = true;
        let p = s.partition_of(g);
        let system = s.partitions[p].system_dimensions;
        s.add_conic_control_point_cois(g, system);
        let coincidents: Vec<_> = nodes_of(&s.d_nodes, &s.d_lists, system)
            .into_iter()
            .filter(|&d| s.d_nodes[d].kind == ConstraintKind::COINCIDENT)
            .collect();
        assert_eq!(coincidents.len(), 2);
        let mut classes = Vec::new();
        for d in coincidents {
            let h = s.d_nodes[d].bonds[0];
            let t = s.bonds[h].t_node.expect("the bond on the conic has a t node");
            let data = s.g_nodes[t].t_node.as_deref().expect("a t node has its data");
            assert!(data.star.is_some() && data.value_set);
            assert_eq!(data.parametric_end, 0);
            assert_eq!(s.g_nodes[t].fixed, FixedState::FIXED);
            assert!(s.geometry(t).internal);
            // The parameter queries of `DCM2_h_node` read the fixed t node: the parameter 0 is at the point (0, 0), and
            // the parameter 1 at the point (2, 0) of the conic.
            let value = data.start;
            let pair = s.bonds[h].pair.expect("a bond of a d node has a pair");
            assert!(s.has_parameter(h) && !s.has_parameter(pair));
            assert!(s.has_fixed_parameter(h) && !s.has_fixed_parameter(pair));
            assert_eq!(s.fixed_t_value(h), Some(value));
            assert!(s.parameter_at(h, value) && !s.parameter_at(h, 1.0 - value));
            assert!(s.fixed_parameter_at(h, value) && !s.fixed_parameter_at(h, 1.0 - value));
            classes.push(s.g_nodes[t].identity_class);
        }
        classes.sort_unstable();
        assert_eq!(classes, [1, 2]);
        assert_eq!(s.partitions[p].global_data.t_nodes, 2);
    }
}
