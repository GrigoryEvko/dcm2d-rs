//! The t node path of `DCM2_h_node::make_fixed_parameter` (0x85a5a0): the t node of a bond, fixed or frozen, in the
//! place of the fixed p node of the path with no t nodes, and `mark_defined_t_nodes` (0x25cab0) of the prune (task
//! C.1ml).

use dcm_frustum::app::Application;

use super::{TNodeData, TNodeKind};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, FixedState, GNode};
use crate::system::type_classes::TtStatus;
use crate::system::{Partition, System};

/// The `DCM_bs_rigidity` of a rigid spline (node data +36)
const RIGID_SPLINE: i32 = 0;

impl<F: Application> System<F> {
    /// `DCM2_h_node::make_fixed_parameter(end, false, false)` (0x85a5a0) of the bond `h`, with its two paths: with
    /// `use_t_nodes` for the partition of the g node of `h`, the t node path ([`Self::make_fixed_t_parameter`]), else
    /// the p node path ([`Self::make_fixed_parameter`]). O(n) in the p nodes of the g node.
    pub(crate) fn make_fixed_bond_parameter(&mut self, h: Id<Bond>, end: i32) {
        if self.use_t_nodes(self.partition_of(self.bonds[h].g_node)) {
            self.make_fixed_t_parameter(h, end);
        } else {
            self.make_fixed_parameter(h, end);
        }
    }

    /// The t node path of `DCM2_h_node::make_fixed_parameter(end, false, false)` (0x85a5a0) of the bond `h` on the
    /// curve C. The result is the t node. O(1).
    ///
    /// 1. The active types tables of the partition of C with the status 2 (read only) get the status 1 for the call.
    /// 2. `DCM2_h_node::make_t_node` ([`Self::h_make_t_node`]).
    /// 3. If C and the g node at the other end of `h` are frozen (+140 is 1), slot 91 (`DCM2_t_node::freeze(false)`,
    ///    [`Self::freeze_t_node`]). Else slot 61 of the node data of C (`fixed_parameterisation`,
    ///    [`Self::fixed_parameterisation`]) selects slot 86 (`DCM2_t_node::fix`, [`Self::fix_t_node`]). Else a root
    ///    curve (slot 127) that is not a spline, with `end` not 0, selects the freeze, and each other case the fix.
    /// 4. `set_parametric_end(end)` (0xaff540, +560), and the identity class (+144) of the t node is the counter +2508
    ///    of the partition after its increment.
    /// 5. A fixed t node (+140 is 0) moves its count from the free count (+148) to the fixed count (+152) of the global
    ///    data: the port keeps the sum of the two counts. Then the types tables get their status back.
    ///
    /// Measured with `gdb` in the feat session of the seed 193 (with t nodes): four calls from
    /// `add_control_point_coi_if_required` (0x310170), each with the status 0, a fixed conic, and slot 86.
    ///
    /// With the status 1, the initialise of the t node makes its scalar type class (`create_new_type_classes` of
    /// `DCM2_g_node::initialise`, 0x5fa9b0), and the fix or the freeze excites it.
    ///
    /// # Panics
    ///
    /// For the panics of the called functions.
    pub(crate) fn make_fixed_t_parameter(&mut self, h: Id<Bond>, end: i32) -> Id<GNode> {
        let curve = self.bonds[h].g_node;
        let p = self.partition_of(curve);
        let status = self.type_classes.status(p, self.active_tt(p));
        if status == TtStatus::READ_ONLY {
            self.set_types_status(p, TtStatus::MODIFY);
        }
        let t = self.h_make_t_node(h);
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let other = self.bonds[pair].g_node;
        let frozen = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed == FixedState::FROZEN;
        let freeze = if frozen(self, curve) && frozen(self, other) {
            true
        } else if self.fixed_parameterisation(curve) {
            false
        } else {
            end != 0 && self.geometry(self.root_curve(curve)).kind != GeometryKind::SPLINE
        };
        if freeze {
            self.freeze_t_node(t);
        } else {
            self.fix_t_node(t);
        }
        self.g_nodes[t]
            .t_node
            .as_deref_mut()
            .expect("a t node has its data")
            .parametric_end = end;
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        self.g_nodes[t].identity_class = plan.identity_count;
        if status == TtStatus::READ_ONLY {
            self.set_types_status(p, status);
        }
        t
    }

    /// `DCM2_h_node::make_t_node()` (0xafd100) of the bond `h`: a new `DCM2_t_node(globals, global data, h,
    /// unknown_list, false)` (0xafea90) at the head of the unknown list of the partition of the g node of `h`, which
    /// goes to +80 of `h`. Then `DCM2_t_node::initialise_internal` (0xafed10): +32 of the geometry becomes 0 (the
    /// geometry is internal), slot 194 (`initialise`, [`Self::initialise_t_node`], with the t star), and slot 197
    /// (`initialise_after_constraints`, [`Self::t_initialise_after_constraints`]). O(1).
    ///
    /// # Panics
    ///
    /// With `collect_constraint_loops(2)`: the `DCM2_constraint_loop` "h_node::make_t_node" has no port.
    pub(crate) fn h_make_t_node(&mut self, h: Id<Bond>) -> Id<GNode> {
        let p = self.partition_of(self.bonds[h].g_node);
        let mut data = TNodeData::new(TNodeKind::Bond);
        data.bond = Some(h);
        let t = self.new_t_g_node(p, data);
        self.bonds[h].t_node = Some(t);
        self.geometry_mut(t).internal = true;
        self.initialise_t_node(p, t);
        self.t_initialise_after_constraints(t);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the DCM2_constraint_loop \"h_node::make_t_node\" of DCM2_h_node::make_t_node (0xafd100) comes with task {}",
            super::TASK
        );
        t
    }

    /// `DCM2_between_fixed::mark_defined_t_nodes()` (0x25cab0) of the partition `p`, after `add_simple_constraints` at
    /// the decompiled line 599 of `prune_overconstrained`. O(d) in the d nodes of `dimension_list`.
    ///
    /// With `use_t_nodes`, each d node of `dimension_list` (+104) from the head with an active first bond (the dword
    /// +52 is not one) and a t node (+80) at its first bond or at the pair of that bond: if slot 276
    /// (`constraint_solvability_state(1, 1, false)`, [`Self::ends_solvability_state`]) gives 1 or less and
    /// `in_parallel_with_dependence(false)` is `false`, `process_defined_t_node` (0x25c980) of the two bonds. That
    /// function acts only on a free t node (`DCM2_g_node::free`, +140 is more than 1):
    /// `DCM2_t_node::compute_from_defining_bond` (0xb00240) in the apply states of the system and 0, and
    /// `DCM2_t_node::effectively_fix` (0xb019d0) if the two values agree and the constrained value of the class can
    /// merge.
    ///
    /// # Panics
    ///
    /// For a free t node in `process_defined_t_node`: `compute_from_defining_bond` and `effectively_fix` have no port
    /// (task C.1ml). For the panics of [`Self::ends_solvability_state`].
    pub(crate) fn mark_defined_t_nodes(&self, p: Id<Partition>) {
        if !self.use_t_nodes(p) {
            return;
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let h1 = self.d_nodes[d].bonds[0];
            let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
            if self.bonds[h1].passive || (self.bonds[h1].t_node.is_none() && self.bonds[h2].t_node.is_none()) {
                continue;
            }
            if self.ends_solvability_state(d, 1) <= 1 && !self.in_parallel_with_dependence(d) {
                for h in [h1, h2] {
                    self.process_defined_t_node(h);
                }
            }
        }
    }

    /// `DCM2_between_fixed::process_defined_t_node(h)` (0x25c980) of the bond `h`: no change without a free t node
    /// (+80, `DCM2_g_node::free`: +140 is more than 1). O(1).
    ///
    /// # Panics
    ///
    /// For a free t node: `DCM2_t_node::compute_from_defining_bond` (0xb00240) and `DCM2_t_node::effectively_fix`
    /// (0xb019d0) have no port (task C.1ml).
    fn process_defined_t_node(&self, h: Id<Bond>) {
        // `DCM2_g_node::free` (0x5e5510) compares +140 as an unsigned value: each value other than 0 and 1 is free.
        if self.bonds[h]
            .t_node
            .is_some_and(|t| !matches!(self.g_nodes[t].fixed.0, 0 | 1))
        {
            super::t_node_stop(
                "process_defined_t_node (0x25c980) of a free t node in DCM2_between_fixed::mark_defined_t_nodes",
                0x25_cab0,
            );
        }
    }

    /// Slot 61 of the node data of the curve `g` (`fixed_parameterisation`): `true` if the parameterisation of the
    /// curve cannot change. O(k) in the depth of the split children.
    ///
    /// - A spline (`DCM2_spline_g_node_data::fixed_parameterisation`, 0x5dfec0): `effective_parameterisation`
    ///   (0x9986e0) is 0. It is 0 for a rigid spline (+36 is 0), for a fixed spline (+140 is 0), and for a spline in a
    ///   rigid set. Else it is the parameterisation (+48).
    /// - Each other curve (`DCM2_g_node_data::fixed_parameterisation`, 0x5de8a0): for a curve that is its own root
    ///   curve (slot 5 of the node data, [`Self::root_curve`]), `true` if the curve is fixed (+140 is 0), is in a rigid
    ///   set, or is not a regenerated parametric (`a_regenerated_parametric(false)`). Else slot 61 of the root curve.
    pub(crate) fn fixed_parameterisation(&self, g: Id<GNode>) -> bool {
        let fixed = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed == FixedState::FIXED || s.in_rigid_set(g);
        if self.geometry(g).spline.is_some() {
            let spline = self.spline(g);
            let parameterisation = if spline.rigidity == RIGID_SPLINE || fixed(self, g) {
                0
            } else {
                spline.parameterisation
            };
            return parameterisation == 0;
        }
        let root = self.root_curve(g);
        if root != g {
            return self.fixed_parameterisation(root);
        }
        fixed(self, g) || !self.a_regenerated_parametric(g, false)
    }

    /// Slot 127 of the curve `g` (`DCM2_g_node::root_curve` with `DCM2_g_node_data::root_curve`, 0x5df4d0): the node
    /// itself if slot 62 (`original`) gives the node, else the root curve of its original. O(k) in the depth of the
    /// split children.
    ///
    /// # Panics
    ///
    /// For an offset curve: `DCM2_offset_g_node_data::root_curve` (0x769bb0) has no port here.
    pub(crate) fn root_curve(&self, g: Id<GNode>) -> Id<GNode> {
        let root = self.split_original(g);
        assert!(
            self.g_nodes[root].offset_parent.is_none(),
            "DCM2_offset_g_node_data::root_curve (0x769bb0) of an offset curve in make_fixed_parameter (0x85a5a0) \
             comes with task {}",
            super::TASK
        );
        root
    }
}
