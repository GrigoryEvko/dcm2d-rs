//! The splines in sets: `process_spline_and_set_stack` (0x9a1ad0), the last step of `process_splines_wrt_sets`
//! (0x9a3270) in `process_spline_g_nodes` (task C.1gm).
//!
//! A rigid spline (or a fixed spline, or a spline in a rigid set of the application) and its control points become
//! one rigid body. A spline with no set gets an internal `DCM2_set_g_node` of the type 10 (the constructor argument
//! `a6`, the byte +608, is `true`) at the head of the unknown list. The spline and each control point go into the set
//! (`DCM2_g_node::add_to_set`, 0x5faf70). Then the DEPENDENCE d nodes from the spline to its control points, and the
//! PARAMETER_VALUE d nodes of the clamped ends with their COINCIDENT d nodes, become passive: the static `prune`
//! (0x9882e0) gives each one the status of its solvability state in the set.
//!
//! The set stays until the reset. Then `clean_up_nodes` calls `DCM2_set_g_node::clean_up` (0x9649c0): each member gets
//! its clean up, and the internal set erases itself (`DCM2_set_g_node::erase`, 0x961d90), which puts its members into
//! the list of the set, at the position of the set (refer to `clean_up_set`).
//!
//! `gdb` measured the path in the `wide` model of the seed 6615 (task C.1fv): a LOCK_WHOLE on a flexible spline with
//! four control points.

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::move_evaluate::G_MOVED;
use super::nodes::{Bond, DNode, FixedState, GNode, Geometry};
use super::set_node::{SetKind, SetNodeData};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, move_to_tail, nodes_of};
use crate::model::view::ApplyState;

/// `DCM_BS_DEPENDENCE_INTERP`: slot 52 (`an_interp_dependent_spline`, 0x987ed0) gives `true` for it.
const INTERP: i32 = 1;
/// The bit 0 of d node +296: a d node that the walk of the bonds does not stack.
const D_BIT_0: u32 = 1;
/// The bits 0x20 and 0x40 of d node +296 (a fixed parameter, an equal parameter).
const D_PARAMETER_BITS: u32 = 0x60;
/// The bit 0x20 of d node +296 (a fixed parameter).
const D_FIXED_PARAMETER: u32 = 0x20;
/// The bit 1 of d node +296, which the static `prune` (0x9882e0) writes.
const D_PRUNED: u32 = 2;
/// The bit 19 of the flag word +488 (bit 3 of the byte +490), which the set gets from the spline.
const G_BIT_19: u32 = 0x8_0000;
/// The types of `DCM2_between_fixed_type` (0x540dc0): the bits of 0x3000000010F4 for the types 0 to 45.
const BETWEEN_FIXED_TYPES: u64 = 0x3000_0000_10F4;
/// The status 14 (`PRUNED`) of the static `prune`.
const PRUNED: i32 = 14;
/// The status 4 (`BETWEEN_FIXED`) of the static `prune`.
const BETWEEN_FIXED: i32 = 4;

impl<F: Application> System<F> {
    /// `process_spline_and_set_stack(stack, list, D, rigidity)` (0x9a1ad0). The splines come from the top of the stack
    /// (`stack` holds them from the bottom). `list` is the g list of the new sets, and `d` the system dimension list.
    /// O(s (b + n)) for s splines with b bonds and n control points.
    ///
    /// For each spline g:
    ///
    /// 1. The set S is the set of g (`my_set`), and the flag `own` is `true`. Else the rigidity `RIGID` makes a new
    ///    internal set, and the rigidity `SCALABLE` a new internal scalable set ([`Self::new_internal_set_of`]). Then
    ///    slot 194 (`initialise`), and `add_to_set(g, S)`.
    /// 2. A frozen g (+140 is 1) with no bit 3 of +492 freezes S (slot 91, `freeze(true)`). The bit 19 of +488 of g
    ///    goes to S.
    /// 3. Each control point (slot 23, `n_control_points`) that is in no set goes into S. A control point in S with
    ///    `own` changes nothing. With no change, `own` stays `true`. An interpolation dependent spline (slot 52) gives
    ///    each condition to [`Self::ic_move_to_set`] in place of its control points, and `own` becomes `false`.
    /// 4. If `own` is `false`: `update_contains_fixed` and slot 92 (`update_unmovable_status`) of S
    ///    ([`Self::set_initialise_after_constraints`]). Then [`Self::prune_set_bonds`] and
    ///    [`Self::internal_equal_derivatives_in_set`]. The manager globals +352 (a geometry positions cache, slot
    ///    320 of S) is null in the port.
    ///
    /// # Panics
    ///
    /// For the rigidities `UNI_SCALABLE` and `BI_SCALABLE`, for a control point in a different set (a
    /// `DCM2_clone_g_node`, 0x2f5b40), for a spline with fixed offsets (`gather_offset_tree`, 0x76aa90), and where the
    /// called functions panic: task C.1gm. Also for an interpolation dependent spline: [`Self::ic_move_to_set`] is
    /// ported, but a later step gives a difference in the matrix session 4523.
    pub(crate) fn process_spline_and_set_stack(
        &mut self,
        stack: &[Id<GNode>],
        list: Id<NodeList<GNode>>,
        rigidity: &str,
    ) {
        for &g in stack.iter().rev() {
            let (set, mut own) = match self.my_set(g) {
                Some(set) => (set, true),
                None => {
                    let kind = match rigidity {
                        "RIGID" => SetKind::Rigid,
                        "SCALABLE" => SetKind::Scalable,
                        _ => panic!(
                            "process_spline_and_set_stack (0x9a1ad0) with the rigidity {rigidity} comes with task \
                             C.1gm"
                        ),
                    };
                    let p = self.partition_of(g);
                    let set = self.new_internal_set_of(list, kind);
                    self.initialise_g_node(p, set);
                    self.add_to_set(g, set);
                    (set, false)
                }
            };
            if self.g_nodes[g].fixed == FixedState::FROZEN && self.g_nodes[g].flags_492 & 8 == 0 {
                self.freeze_set(set);
            }
            if self.g_nodes[g].flags & G_BIT_19 != 0 {
                self.g_nodes[set].flags |= G_BIT_19;
            }
            let mut unchanged = true;
            // `spline_dependee(i, &ic)`: an interpolation dependent spline gives its conditions (`n_interp_conditions`),
            // each spline else its control points (`n_control_points`).
            let interp = self.spline(g).dependence == INTERP;
            // Measured in the matrix session 4523: with `ic_move_to_set` the walk goes on, and the first difference is
            // in `DCM2_prune_set_parallels` (0x4eae00) of `prune_overconstrained`. The original reads the direction of
            // the line 26 in `DCM2_t_make_parallel` (from `DCM2_set_parallels_pruner::prune_loops`), where the port
            // reads the base point of that line in its rule pass. The other 104 sessions of this stop go to later
            // stops, and none agrees.
            assert!(
                !interp,
                "DCM2_ic_node::move_to_set (0x6251f0) of an interpolation dependent spline in \
                 process_spline_and_set_stack (0x9a1ad0): the port (ic_move_to_set) gives a difference in \
                 DCM2_prune_set_parallels (0x4eae00), task C.1gm"
            );
            let count = if interp {
                self.spline(g).conditions.len()
            } else {
                self.spline(g).control_nodes.len()
            };
            for i in 0..count {
                if interp {
                    unchanged = false;
                    self.ic_move_to_set(g, i, set);
                    continue;
                }
                let Some(cp) = self.control_point(g, i) else {
                    continue;
                };
                match self.my_set(cp) {
                    None => {
                        unchanged = false;
                        self.add_to_set(cp, set);
                    }
                    Some(other) if own && other == set => {}
                    Some(_) => panic!(
                        "the DCM2_clone_g_node (0x2f5b40) of a control point in a different set in \
                         process_spline_and_set_stack (0x9a1ad0) comes with task C.1gm"
                    ),
                }
            }
            own &= unchanged;
            if own {
                continue;
            }
            assert!(
                !self.fixed_offsets_of(g),
                "gather_offset_tree (0x76aa90) of a spline with fixed offsets in process_spline_and_set_stack \
                 (0x9a1ad0) comes with task C.1gm"
            );
            self.set_initialise_after_constraints(set);
            self.prune_set_bonds(g);
            self.internal_equal_derivatives_in_set(g);
        }
    }

    /// The constructors `DCM2_geometry(10, null, g2, mg, true)` and `DCM2_set_g_node(geometry, list, 10, gd, mg, true,
    /// false, false, false, false)` (0x95edc0) of `process_spline_and_set_stack`: an internal rigid set at the head of
    /// `list`. O(1).
    ///
    /// The g node constructor (0x5e4ee0) keeps the given geometry (`make_geometry_data` with `a1` and `a3`), thus the
    /// geometry is a plain `DCM2_geometry` with no cache, and the set gets the next creation number
    /// (`set_creation_number`, 0x5e46c0). The byte +608 is `true`. The set has no application pointer and no
    /// application member.
    pub(crate) fn new_internal_set(&mut self, list: Id<NodeList<GNode>>) -> Id<GNode> {
        self.new_internal_set_of(list, SetKind::Rigid)
    }

    /// [`Self::new_internal_set`] for a set of the class `kind`: for `SetKind::Scalable`, the constructors
    /// `DCM2_geometry(7, null, g2, mg, true)` and `DCM2_scalable_set_g_node(geometry, list, gd, mg, true)` (0x735570)
    /// of `process_spline_and_set_stack`. That constructor calls the `DCM2_set_g_node` constructor with the type 7 and
    /// the byte +608 `true`, then writes the scaling centre code 1 (+688) and a null centre (+672, +680). O(1).
    ///
    /// # Panics
    ///
    /// For the uni- and the bi-scalable sets, whose geometry gets the scale direction of the spline (task C.1gm).
    pub(crate) fn new_internal_set_of(&mut self, list: Id<NodeList<GNode>>, kind: SetKind) -> Id<GNode> {
        let geometry_kind = match kind {
            SetKind::Rigid => GeometryKind::SET,
            SetKind::Scalable => GeometryKind::SCALABLE_SET,
            SetKind::UniScalable | SetKind::BiScalable => panic!(
                "the internal uni- or bi-scalable set of process_spline_and_set_stack (0x9a1ad0) comes with task \
                 C.1gm"
            ),
        };
        let mut geometry = Geometry::new(geometry_kind, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let set = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, Some(list), None);
        let members = self.g_lists.insert(NodeList::new());
        self.set_lists.insert(members, set);
        self.g_nodes[set].app_set = Some(Box::new(SetNodeData {
            kind,
            members,
            byte_608: true,
            mean: d3u::geom::Vec2::ZERO,
            unmovable: 0,
            fixed_members: 0,
            frozen_members: 0,
            fixed_member: None,
            scaling_centre: 1,
            scaling_centre_geometry: AppPtr::NULL,
            deduced_centre: None,
            direction: None,
            app_members: Vec::new(),
            passive: None,
        }));
        self.set_creation_number(set);
        set
    }

    /// `DCM2_g_node::add_to_set(set)` (0x5faf70). O(1), plus the unmovable status of the set.
    ///
    /// A node of `set` does not change. Else the node goes to the head of the member list of `set` (slot 20,
    /// `move_to_list`). With `use_type_classes` (the manager globals byte +16, option 1038100, or option 10510 more
    /// than 0), slot 93 of the set (`update_unmovable_status(+140 of the node)`, [`Self::update_unmovable_status_for`])
    /// and `add_to_local_classes` (0x5f84a0, [`Self::add_to_local_classes`]) follow.
    ///
    /// # Panics
    ///
    /// For a node in a different set: `remove_from_set` (0x5f8410) comes with task C.1gm.
    pub(crate) fn add_to_set(&mut self, g: Id<GNode>, set: Id<GNode>) {
        let old = self.my_set(g);
        if old == Some(set) {
            return;
        }
        assert!(
            old.is_none(),
            "DCM2_g_node::remove_from_set (0x5f8410) in add_to_set (0x5faf70) comes with task C.1gm"
        );
        let members = self.set_members_list(set);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(members), None);
        if self.use_type_classes() {
            let state = self.g_nodes[g].fixed;
            self.update_unmovable_status_for(set, state);
            self.add_to_local_classes(g, set);
        }
    }

    /// Slot 91 of a free set (`DCM2_g_node::freeze(true)`, 0x5e6240): +140 becomes 1, then slot 93
    /// (`update_unmovable_status(1)`). O(m) in the members.
    ///
    /// # Panics
    ///
    /// For a set that is not free: the other arm of `freeze` comes with task C.1gm.
    fn freeze_set(&mut self, set: Id<GNode>) {
        assert!(
            self.g_nodes[set].fixed == FixedState::FREE,
            "DCM2_g_node::freeze (0x5e6240) of a set that is not free comes with task C.1gm"
        );
        self.g_nodes[set].fixed = FixedState::FROZEN;
        self.update_unmovable_status_for(set, FixedState::FROZEN);
    }

    /// `DCM2_g_node::fixed_offsets()` (0x76a880): `true` if an offset node of `g`, or an offset of an offset in any
    /// depth, is fixed or frozen. O(n) in the offsets.
    pub(crate) fn fixed_offsets_of(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g]
            .offsets
            .iter()
            .any(|&o| self.g_nodes[o].fixed.0 <= 1 || self.fixed_offsets_of(o))
    }

    /// The bond walk of `process_spline_and_set_stack` (0x9a1ad0, decompiled lines 509 thru 692) for the spline `g`.
    /// O(b + n) in the bonds and the control points.
    ///
    /// The bonds of g (+168) whose d node has no bit 0 of +296 go on a stack from the head, and the walk takes them
    /// from the top. The walk runs in the apply state 0 (`DCM2_apply_transforms`). Before the first bond, a
    /// `DCM2_auto_reset_flag` marks each control point (slot 33), or for an interpolation dependent spline the g node of
    /// each condition (`compute_gnode`). For a bond to a marked node, its d node D with no
    /// dimension type (`DCM2_v_node::a_dimension`), a status that is not 14, and no bit 0x20 or 0x40 of +296 goes:
    ///
    /// - A PARAMETER_VALUE (46) has a p node (`DCM2_g_node::parameter_node` of its first end): the d node of the bond
    ///   of the p node (+112) is C, the COINCIDENT of the fixed parameter.
    /// - With no t nodes: the manager globals byte +19 is 0, thus [`Self::prune_in_set`] of D, and then of C.
    /// - With t nodes: [`Self::fix_set_bond_t_parameter`] of the bond. No d node is pruned.
    ///
    /// # Panics
    ///
    /// For the panics of the prune and of the fixed t parameter.
    fn prune_set_bonds(&mut self, g: Id<GNode>) {
        let bonds: Vec<Id<Bond>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .filter(|&h| self.d_nodes[self.bonds[h].d_node].flags & D_BIT_0 == 0)
            .collect();
        if bonds.is_empty() {
            return;
        }
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        // An interpolation dependent spline marks the g node of each condition (`DCM2_ic_node::compute_gnode`,
        // 0x6203d0: with a g node +104, the other end of the DEPENDENCE +152, else the g node).
        let flagged: HashSet<Id<GNode>> = if self.spline(g).dependence == INTERP {
            self.spline(g)
                .conditions
                .iter()
                .filter_map(|c| c.g_node.map(|ic| c.dependence.map_or(ic, |h| self.other_node(h))))
                .collect()
        } else {
            (0..self.spline(g).control_nodes.len())
                .filter_map(|k| self.control_point(g, k))
                .collect()
        };
        let p = self.partition_of(g);
        for &h in bonds.iter().rev() {
            if !flagged.contains(&self.other_node(h)) {
                continue;
            }
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if crate::numeric::cache::a_dimension(node.kind)
                || self.d_status(d) == PRUNED
                || node.flags & D_PARAMETER_BITS != 0
            {
                continue;
            }
            let coincident = (node.kind == ConstraintKind::PARAMETER_VALUE)
                .then(|| self.parameter_node_of_value(d))
                .flatten()
                .map(|pn| self.bonds[self.p_nodes.nodes[pn].bond].d_node);
            if self.use_t_nodes(p) {
                self.fix_set_bond_t_parameter(g, h);
                continue;
            }
            self.prune_in_set(d);
            if let Some(c) = coincident {
                self.prune_in_set(c);
            }
        }
        self.globals.apply_state = saved;
    }

    /// The t node branch of the bond walk of `process_spline_and_set_stack` (0x9a1ad0, decompiled lines 655 thru 667)
    /// for the bond `h` of the spline `g`. O(n) in the nodes of the model changes, plus the t node.
    ///
    /// Only a COINCIDENT (the type 6) acts. If the spline has the bit 5 of +488 ([`G_MOVED`]), an index in the model
    /// changes of the partition (+2664, `DCM2_model_changes::index`, 0x6f5e60), and the flags 286 at that index, the
    /// d node does not change. Else the d node gets the bit 1 of +296, and a bond with no t node (+80) gets
    /// `DCM2_h_node::make_fixed_parameter(0, false, false)` (0x85a5a0, [`Self::make_fixed_bond_parameter`]): the fixed
    /// t node of the bond.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::make_fixed_bond_parameter`].
    fn fix_set_bond_t_parameter(&mut self, g: Id<GNode>, h: Id<Bond>) {
        const MOVED_SHAPE: u32 = 286;
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
            return;
        }
        let p = self.partition_of(g);
        let moved = self.g_nodes[g].flags & G_MOVED != 0
            && self.partitions[p].model_changes.as_ref().is_some_and(|changes| {
                changes
                    .nodes
                    .iter()
                    .position(|&x| x == g)
                    .is_some_and(|i| changes.flags.get(i) == Some(&MOVED_SHAPE))
            });
        if moved {
            return;
        }
        self.d_nodes[d].flags |= D_PRUNED;
        if self.bonds[h].t_node.is_none() {
            self.make_fixed_bond_parameter(h, 0);
        }
    }

    /// `DCM2_ic_node::move_to_set(set)` (0x6251f0) of the condition `i` of the interpolation dependent spline `g`.
    /// O(1), plus the prune.
    ///
    /// 1. The dependee: the other end of the DEPENDENCE (+152), else the g node (+104). A dependee in no set goes into
    ///    `set` (`add_to_set`). A dependee in `set` does not change.
    /// 2. The types 2, 3, 4, and 6 fix their variables (`fix_variable`, the bonds +160 and +168). The port makes no
    ///    such variable, thus the types `COI` (0) and `G_COI` (1) go to step 3 directly.
    /// 3. The d nodes of the bonds +152, +160, and +168 get slot 58 (`prune(PRUNED)`, [`Self::prune_d_node`]) and the
    ///    bit 1 of +296. The bonds +160 and +168 are null in the port.
    /// 4. The t node (+184) and the ted star (+192) are null with no t nodes.
    ///
    /// # Panics
    ///
    /// For a dependee in another set (a `DCM2_clone_g_node` with an IDENTICAL), for a condition of another type, and
    /// with t nodes (task C.1gm).
    fn ic_move_to_set(&mut self, g: Id<GNode>, i: usize, set: Id<GNode>) {
        let c = self.spline(g).conditions[i];
        assert!(
            matches!(c.kind, 0 | 1),
            "DCM2_ic_node::move_to_set (0x6251f0) of a condition of the type {} (fix_variable) comes with task C.1gm",
            c.kind
        );
        assert!(
            !self.use_t_nodes(self.partition_of(g)),
            "DCM2_ic_node::move_to_set (0x6251f0) with t nodes (ensure_fixed of the t node +184) comes with task C.1gm"
        );
        if let Some(dependee) = c.dependence.map(|h| self.other_node(h)).or(c.g_node) {
            match self.my_set(dependee) {
                None => self.add_to_set(dependee, set),
                Some(other) if other == set => {}
                Some(_) => panic!(
                    "the DCM2_clone_g_node (0x2f5b40) of the dependee of a condition in a different set in \
                     DCM2_ic_node::move_to_set (0x6251f0) comes with task C.1gm"
                ),
            }
        }
        if let Some(h) = c.dependence {
            let d = self.bonds[h].d_node;
            let _ = self.prune_d_node(d, crate::model::status::NodeStatus::Pruned);
            self.d_nodes[d].flags |= D_PRUNED;
        }
    }

    /// The static `prune(D)` (0x9882e0) of the spline set file with no t nodes. O(1).
    ///
    /// Slot 276 (`constraint_solvability_state(0, 1, false)`, [`Self::constraint_solvability_state`] with the graph 1)
    /// gives the state s:
    ///
    /// - 2: the status 4 (slot 29). A d node of a between-fixed type (`DCM2_between_fixed_type`, 0x540dc0) that is
    ///   satisfied (slot 107 with 0, 0, 0) stays active. Else it becomes passive (`make_passive`).
    /// - 1: the status 4, and the d node becomes passive.
    /// - 4: no change.
    /// - 0, 3, and each other state: the status 14, and the d node becomes passive.
    ///
    /// Each state that is not 4 sets the bit 1 of +296.
    fn prune_in_set(&mut self, d: Id<DNode>) {
        let state = self.constraint_solvability_state(d, 1);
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

    /// The internal equal derivatives of `process_spline_and_set_stack` (0x9a1ad0, decompiled lines 693 thru 957) of
    /// the spline `g`: each bond of g whose d node is an internal equal derivative goes on a stack. A d node with an
    /// active first bond (+52 is not 1) and the bit 0x20 of +296 compares the derivatives of the two ends. O(b) in the
    /// bonds.
    ///
    /// # Panics
    ///
    /// For such a d node: the compare of the derivatives (`equal_derivative_handler::other` and slot 61 of the spline)
    /// comes with task C.1gm.
    fn internal_equal_derivatives_in_set(&self, g: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !self.an_internal_equal_derivative(d) {
                continue;
            }
            let first = self.d_nodes[d].bonds[0];
            assert!(
                self.bonds[first].passive || self.d_nodes[d].flags & D_FIXED_PARAMETER == 0,
                "the compare of the derivatives of an internal equal derivative with a fixed parameter in \
                 process_spline_and_set_stack (0x9a1ad0) comes with task C.1gm"
            );
        }
    }

    /// `DCM2_set_g_node::clean_up()` (slot 37, 0x9649c0) of the set `set` in the unknown list, in the loop "gtemp2"
    /// of `clean_up_nodes` (0x640850). O(m) in the members, plus their clean up.
    ///
    /// For a uni-scalable, a bi-scalable, or a scalable set, `DCM2_non_rigid_set::clean_up` (0x73ac70) comes first:
    /// the deduced centre (+680) becomes `None` and the scaling centre code (+688) becomes 1.
    ///
    /// 1. `DCM2_types_tables::clean_up` (0xb35cf0) of the local types tables (+616): each local class goes, with the
    ///    type nodes of the tt 2 of its members ([`Self::erase_local_tables`]). Measured with `gdb` in the `api` session
    ///    of the seed 300: each `complete_local_tables` of the uni-scalable set reads new tables and new classes, and
    ///    a member that left the set in between has no class in them.
    /// 2. A member whose slot 13 of its node data (the offset base) is a different node and whose slot 55
    ///    (`system(false)`) is `true` goes into a temporary list, which deletes it.
    /// 3. Each member from the head: a member of the type 12 becomes the type 2 (`set_type`, `set_degrees_of_freedom`),
    ///    then slot 37 of the member ([`Self::clean_up_listed_g_node`]).
    /// 4. `DCM2_g_node::clean_up` (0x5fb440) of the set: with `system(true)` (the internal set of a spline), slot 21
    ///    (`DCM2_set_g_node::erase`, 0x961d90) erases the set ([`Self::erase_internal_set`]). The split child of a set
    ///    is also a system node: step 3 erased its split children, and the erase removes it from the split maps
    ///    ([`Self::erase_set_split_child`]). Else the base clean up.
    ///
    /// The remaining members of an internal set or of a set child (the originals of [`Self::restore_members_of_set`])
    /// then go into the unknown list, and the third loop of `clean_up_nodes` calls
    /// slot 37 of each of them again, as for each other node of the list.
    ///
    /// # Panics
    ///
    /// For a member of step 2: task C.1gm.
    pub(crate) fn clean_up_set(&mut self, set: Id<GNode>) {
        // `DCM2_non_rigid_set::clean_up` (0x73ac70) clears the deduced centre (+680) and writes the code 1 (+688)
        // before the base function.
        let data = self.app_set_data_mut(set);
        if data.kind != SetKind::Rigid {
            data.deduced_centre = None;
            data.scaling_centre = 1;
        }
        self.erase_local_tables(set);
        let members = self.set_members(set);
        for &m in &members {
            assert!(
                self.offset_base(m) == m || !self.system_node(m),
                "the delete of a system member with an offset base in DCM2_set_g_node::clean_up (0x9649c0) comes with \
                 task C.1gm"
            );
        }
        for &m in &members {
            if self.geometry(m).kind == GeometryKind::FIXED_RADIUS_CIRCLE {
                // `set_type(2)` and `set_degrees_of_freedom` (0x591230): `make_split_child(list)` (0x73d1a0) made the
                // circle a fixed radius circle.
                let circle = GeometryKind::CIRCLE;
                self.geometry_mut(m).kind = circle;
                self.geometry_mut(m).type_bit = circle.type_bit();
                self.g_nodes[m].freedoms = circle.freedoms();
            }
            self.clean_up_listed_g_node(m);
        }
        if self.split_nodes.parent.contains_key(&set) {
            // The split child of a set: `system(true)` (0x5e4610) reads the split data, and slot 21 erases it.
            self.release_erased_split_child(set);
            self.erase_set_split_child(set);
        } else if self.geometry_internal(set) {
            self.erase_internal_set(set);
        } else {
            self.clean_up_listed_g_node(set);
        }
    }

    /// `DCM2_set_g_node::restore_set_members()` (slot 255, 0x95d290) of the set `set`: the first loop of
    /// `clean_up_nodes` (0x640850) calls it for each node of the unknown list, from the head, before the clean up of
    /// the sets. O(m) in the members.
    ///
    /// The walk goes from the head of the member list until it comes back to that head. A member m that is a split
    /// child (slot 62, `DCM2_g_node::original`, is not m) gives its original o: the root of its split parents. Slot 67
    /// (`unfixed_g_node`, 0x2771b0) gives null for each g node class, thus no other member takes this branch.
    ///
    /// 1. The target is the set of the application of o (`my_original_set`, 0x5e3d20), else `set`.
    /// 2. `remove_from_set` (0x5f8410) deletes the local type nodes of o ([`Self::remove_local_type_nodes`]).
    /// 3. o goes into the member list of the target (slot 20), then to its tail (`move_to_tail`, 0x7307d0).
    /// 4. If bit 31 of the flags +488 of o is set, or m is frozen (+140 is 1) and o is free (+140 is 2), o becomes
    ///    frozen (`set_fixed_state(1, 0)`).
    ///
    /// The passive repository (+656) has no state in the port.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 5349 (size 30, step 47, the reset of `DCM_add_d`): the
    /// split child of the set has the split child of the spline 13 as its member. The spline goes to the tail of the
    /// member list of the split child of the set, and the erase of that set puts it at the position of the set, the
    /// tail of the unknown list.
    pub(crate) fn restore_members_of_set(&mut self, set: Id<GNode>) {
        let list = self.set_members_list(set);
        let Some(head) = self.g_lists[list].head() else {
            return;
        };
        let mut m = head;
        loop {
            let original = self.split_root(m);
            if original != m {
                let target = self.g_nodes[original].original_set.unwrap_or(set);
                self.remove_local_type_nodes(original);
                let members = self.set_members_list(target);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, original, Some(members), None);
                move_to_tail(&mut self.g_nodes, &mut self.g_lists, original);
                let frozen = self.g_nodes[m].fixed == FixedState::FROZEN;
                let node = &self.g_nodes[original];
                if node.flags & 0x8000_0000 != 0 || (frozen && node.fixed == FixedState::FREE) {
                    self.set_fixed_state(original, FixedState::FROZEN, 0);
                }
            }
            m = self.g_nodes[m]
                .links
                .next()
                .expect("a member of a set is in the circular member list");
            if m == head {
                break;
            }
        }
    }

    /// `DCM2_set_g_node::erase()` (slot 21, 0x961d90) of the internal set `set` in its clean up. O(m) in the members.
    ///
    /// The x2d freedom, the object +632, the direction alignment table, and the passive repository have no state in
    /// the port. The local types tables go first ([`Self::erase_local_tables`]). `remove_members_from_set` calls `DCM2_g_node::remove_set` of each member: an internal
    /// set has no application member. Then `DCM2_node_list::move_to_list` (0x730b20) puts each member, from the head,
    /// at the head of the list of the set ("gtemp2" of `clean_up_nodes`). The third loop of `clean_up_nodes` moves the
    /// nodes of "gtemp2" back into the unknown list, thus the members take the position of the set in their sequence
    /// (refer to `clean_up_g_lists`). Then `DCM2_g_node::erase` (0x5fb5b0): the set has no bond, and its geometry is
    /// internal, thus no `erasing` notice goes to the partition.
    ///
    /// `gdb` measured the `wide` model of the seed 6615: `DCM_check_type` after the reset reads the control points 4, 3,
    /// 2, and 1, the sequence of the member list.
    ///
    /// # Panics
    ///
    /// For a set with a bond or a radius bond: task C.1gm.
    fn erase_internal_set(&mut self, set: Id<GNode>) {
        self.erase_local_tables(set);
        let list = self.g_nodes[set].links.list_field();
        let members = self.set_members_list(set);
        for m in self.set_members(set) {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, m, list, None);
        }
        let bonds = self.g_nodes[set].bonds;
        let radius = self.g_nodes[set].radius_bonds;
        assert!(
            self.bond_lists[bonds].is_empty() && radius.is_none_or(|l| self.radius_bond_lists[l].is_empty()),
            "the erase of an internal set with a bond (DCM2_g_node::erase, 0x5fb5b0) comes with task C.1gm"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, None, None);
        let node = self.g_nodes.remove(set).expect("the internal set is in the arena");
        self.set_lists.remove(&members);
        self.g_lists.remove(members);
        self.bond_lists.remove(bonds);
        if let Some(l) = radius {
            self.radius_bond_lists.remove(l);
        }
        self.geometries.remove(node.geometry);
    }

    /// `process_splines_wrt_sets(list, D)` (0x9a3270): put each spline of `list` into one of four stacks, then
    /// [`Self::process_spline_and_set_stack`] on each stack, in the sequence `RIGID`, `SCALABLE`, `UNI_SCALABLE`,
    /// `BI_SCALABLE`. O(s) in the splines.
    ///
    /// A spline in a set goes into the stack of the type of the set (10 `RIGID`, 7 `SCALABLE`, 8 `UNI_SCALABLE`, 9
    /// `BI_SCALABLE`). A spline with no set goes into the stack `RIGID` if it is rigid (slot 24), fixed (+140 is 0),
    /// or with fixed offsets, or with the bit 3 of +492. Else a `SCALABLE` (slot 26), `UNI_SCALABLE` (the rigidity
    /// 2), or `BI_SCALABLE` (slot 27) spline goes into its stack. A `FLEXIBLE` spline goes into no stack.
    pub(crate) fn process_splines_wrt_sets(&mut self, list: Id<NodeList<GNode>>) {
        let mut stacks: [Vec<Id<GNode>>; 4] = Default::default();
        // `DCM2_g_node_iter` (0x5f9970) walks the members of a set after the set.
        for g in self.g_list_tree(list) {
            if self.geometry(g).kind != GeometryKind::SPLINE {
                continue;
            }
            let stack = if let Some(set) = self.my_set(g) {
                match self.geometry(set).kind.0 {
                    10 => Some(0),
                    7 => Some(1),
                    8 => Some(2),
                    9 => Some(3),
                    _ => None,
                }
            } else {
                let rigidity = self.spline(g).rigidity;
                let node = &self.g_nodes[g];
                if rigidity == 0
                    || node.fixed == FixedState::FIXED
                    || self.fixed_offsets_of(g)
                    || node.flags_492 & 8 != 0
                {
                    Some(0)
                } else {
                    match rigidity {
                        1 => Some(1),
                        2 => Some(2),
                        4 => Some(3),
                        _ => None,
                    }
                }
            };
            if let Some(k) = stack {
                stacks[k].push(g);
            }
        }
        for (stack, name) in stacks.iter().zip(["RIGID", "SCALABLE", "UNI_SCALABLE", "BI_SCALABLE"]) {
            if !stack.is_empty() {
                self.process_spline_and_set_stack(stack, list, name);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;

    #[test]
    fn an_internal_scalable_set_has_the_type_7_and_the_scaling_centre_code_1() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let unknown = s.partitions[s.main].unknown;
        let rigid = s.new_internal_set(unknown);
        let scalable = s.new_internal_set_of(unknown, SetKind::Scalable);
        assert_eq!(s.geometry(rigid).kind, GeometryKind::SET);
        assert_eq!(s.geometry(scalable).kind, GeometryKind::SCALABLE_SET);
        let data = s.app_set_data(scalable);
        assert_eq!(
            (data.kind, data.byte_608, data.scaling_centre),
            (SetKind::Scalable, true, 1)
        );
        assert!(s.geometry(scalable).internal);
        assert_eq!(
            s.g_lists[unknown].head(),
            Some(scalable),
            "the new set is at the head of the list"
        );
    }

    #[test]
    #[should_panic(expected = "the internal uni- or bi-scalable set of process_spline_and_set_stack")]
    fn an_internal_uni_scalable_set_stops() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let unknown = s.partitions[s.main].unknown;
        s.new_internal_set_of(unknown, SetKind::UniScalable);
    }
}
