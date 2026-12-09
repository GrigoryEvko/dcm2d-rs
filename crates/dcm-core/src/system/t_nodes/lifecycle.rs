//! The initialise and the activate of the t nodes and of the t d nodes (task C.1ml).

use dcm_frustum::app::Application;

use super::TDKind;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::status::NodeStatus;
use crate::system::nodes::{DNode, FixedState, GNode};
use crate::system::star::StarKind;
use crate::system::{Partition, System};

impl<F: Application> System<F> {
    /// `DCM2_t_node::initialise()` (slot 194, 0xb02580) of the t node `g` in the partition `p`. O(1).
    ///
    /// 1. The bytes +544 and +545 (the start value is set), +564, and the dword +580 become 0.
    /// 2. Slot 27 of the geometry: `DCM2_scalar_freedom::reset_transform(false)` (0x599a60).
    /// 3. A node whose value comes from its bond (slot 375) locks the help object of the dim end of the bond if the node
    ///    is not free (+28 = 1), else it unlocks it (+28 = 0).
    /// 4. The base `DCM2_g_node::initialise` (0x5fa9b0, [`Self::initialise_base_g_node`]).
    /// 5. Slot 195 (`DCM2_t_node::activate`, 0xafefb0, inline): the global data count +152 for a fixed node (+140 is
    ///    0), else +148. The port keeps the sum of the two counts. A node with a bond (+528) gets its t star
    ///    (`construct_t_star`, 0xafed40).
    ///
    /// # Panics
    ///
    /// For a node with a bond: the dim end of the bond (step 3) and the t star (step 5) have no port.
    pub(crate) fn initialise_t_node(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let (state, undone) = (self.globals.apply_state, self.globals.prepare_undone);
        let epsilon = self.globals.resolutions.relative;
        let data = self.g_nodes[g].t_node.as_deref_mut().expect("a t node has its data");
        data.value_set = false;
        let undo_for_dynamic = data.undo_for_dynamic;
        crate::model::scalar_freedom::reset_transform(
            &mut data.transforms,
            state,
            false,
            undo_for_dynamic,
            undone,
            epsilon,
        );
        if data.bond.is_some() {
            super::t_node_stop(
                "DCM2_t_node::initialise of a t node with a bond (the dim end and construct_t_star)",
                0xb0_2580,
            );
        }
        self.initialise_base_g_node(p, g);
        // A fixed node (+140 is 0) counts at +152, and each other node at +148: the port keeps the sum.
        self.partitions[p].global_data.t_nodes += 1;
    }

    /// `DCM2_t_node::initialise_after_constraints()` (slot 197, 0xafe380) of the t node `t`. O(1).
    ///
    /// With no start value (+544 is 0, as `initialise` leaves it), slot 367 (`initialise_value`, 0xafddd0): a node with
    /// the bond of a t d node (+600) takes the parameter of its dim end in the apply state 0, as
    /// `initialise_value_from_td` ([`Self::initialise_value_from_td`]), and a node with no bond takes the value of its
    /// geometry in the state 0, its start value. The byte +545 (the curve is regenerating, with no read of the
    /// application) is not kept.
    ///
    /// # Panics
    ///
    /// For a node whose value comes from its own bond (slot 375): its parameter in the present state has no port.
    pub(crate) fn t_initialise_after_constraints(&mut self, t: Id<GNode>) {
        let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
        if data.value_set {
            return;
        }
        if data.value_from_h() {
            super::t_node_stop("DCM2_t_node::initialise_value of a t node with a bond", 0xaf_ddd0);
        }
        self.initialise_value_from_td(t);
    }

    /// The dim end of the t node `t` (`DCM2_t_node::dim_end`, 0xb01280): the end of its own bond (+528) for a node whose
    /// value comes from that bond (slot 375), else the end of the bond of its t d node (+600), else `None`. The result
    /// is the d node and the index of the end. O(1).
    fn t_dim_end(&self, t: Id<GNode>) -> Option<(Id<DNode>, usize)> {
        let data = self.g_nodes[t].t_node.as_deref()?;
        let h = if data.value_from_h() { data.bond } else { data.t_d_bond }?;
        let d = self.bonds[h].d_node;
        Some((d, usize::from(self.d_nodes[d].bonds[0] != h)))
    }

    /// The write of the dword +28 of the help object of the dim end of `t` (the lock of the parameter), for a dim end
    /// with a help object: 1 for `locked`, else 0. O(1).
    ///
    /// # Panics
    ///
    /// For a dim end with a help vector and no help parameter (task C.1ml).
    fn t_lock_help(&mut self, t: Id<GNode>, locked: bool) {
        let Some((d, i)) = self.t_dim_end(t) else {
            return;
        };
        let data = &mut self.d_nodes[d].data;
        assert!(
            data.parameters[i].is_some() || data.vectors[i].is_none(),
            "the lock of the help vector of the dim end of a t node comes with task C.1ml"
        );
        if let Some(end) = data.parameters[i].as_mut() {
            end.help.dword_28 = i32::from(locked);
        }
    }

    /// Slot 97 of a t node (`DCM2_t_node::dcm_status`, 0xb03380): the byte +564 is 0 in the port, thus a frozen node
    /// (+140 is 1) gives 1 without the manager globals byte +18, and each other node gives `DCM2_g_node::dcm_status`
    /// ([`Self::dcm_status`]). O(1).
    fn t_dcm_status(&self, t: Id<GNode>) -> i32 {
        if self.g_nodes[t].fixed == FixedState::FROZEN && !self.globals.backdoor.t_nodes_used {
            return 1;
        }
        self.dcm_status(t)
    }

    /// Slot 55 of a t node with `false`: the base `DCM2_g_node::system` (0x5e4610). Bit 0 of +492 selects bit 1 of
    /// +492, else the geometry is internal. O(1).
    fn t_system(&self, t: Id<GNode>) -> bool {
        let flags = self.g_nodes[t].flags_492;
        if flags & 1 != 0 {
            flags & 2 != 0
        } else {
            self.geometry_internal(t)
        }
    }

    /// `DCM2_t_node::fix()` (slot 86, 0xb036d0) of the t node `t`: a fixed node becomes free, and each other node
    /// becomes fixed. O(1) plus one callback.
    ///
    /// 1. A node that is not fixed with a type class gets slot 44 of the class.
    /// 2. The short path (a system node, a part child, a lock, or the bit 2 of +32 of the geometry) has no port.
    /// 3. +516 gets +508. A node that is not fixed gets `set_fixed_state(0, 0)` and `lock_parameter` (0xb02030, the
    ///    dword +28 = 1 of the help object of its dim end). A fixed node gets `set_fixed_state(2, 0)`, slot 29
    ///    (`set_status(16, false)`), and +28 = 0 of that help object.
    /// 4. +508 becomes 0, and +496 gets slot 97 ([`Self::t_dcm_status`]). Then slot 209
    ///    (`DCM2_t_node::frustum_change_status(+504, +496)`, 0xafe790): with an application pointer and no system node
    ///    (`has_application_pointer`, 0xafe330), `DCM2_pn_change_status` (0x5c2240) sends `p_status` on a change.
    ///    Then +504 gets +496 and +516 gets +508.
    ///
    /// # Panics
    ///
    /// For the type class of step 1 and the short path of step 2 (task C.1ml).
    pub(crate) fn fix_t_node(&mut self, t: Id<GNode>) {
        let free = self.g_nodes[t].fixed != FixedState::FIXED;
        if free && self.type_classes.type_nodes.keys().any(|k| k.0 == t) {
            super::t_node_stop("slot 44 of the type class of DCM2_t_node::fix", 0xb0_36d0);
        }
        let short = self.t_system(t) || self.part_parent(t) != t || self.fixing_by_lock(t);
        if short {
            super::t_node_stop("the short path of DCM2_t_node::fix", 0xb0_36d0);
        }
        let node = &mut self.g_nodes[t];
        node.previous_underdefined[1] = node.underdefined;
        if free {
            self.set_fixed_state(t, FixedState::FIXED, 0);
            self.t_lock_help(t, true);
        } else {
            self.set_fixed_state(t, FixedState::FREE, 0);
            // The internal status 16 (`UNKNOWN`).
            self.set_g_status(t, 16);
            self.t_lock_help(t, false);
        }
        self.g_nodes[t].underdefined = 0;
        let status = self.t_dcm_status(t);
        let old = self.g_nodes[t].previous_status[1];
        self.g_nodes[t].status = status;
        let ap = self.geometry(t).app;
        if !self.t_system(t) && !ap.is_null() {
            self.p_change_status(old, status, ap);
        }
        let node = &mut self.g_nodes[t];
        node.previous_status[1] = node.status;
        node.previous_underdefined[1] = node.underdefined;
    }

    /// `DCM2_t_equal_derivative_d_node::set_alignment(null)` (slot 258, 0xaf59a0) of the t d node `d`. O(1).
    ///
    /// The ed alignment of the dimension data (its slot, `ed_alignment`). The value 2 takes `current_alignment`
    /// (0xaf56f0, [`Self::t_current_alignment`]). The result 0 sets the flag 0x10 of the data (+120), and each other
    /// result clears it.
    pub(crate) fn t_equal_derivative_set_alignment(&mut self, d: Id<DNode>) {
        let mut a = self.d_nodes[d].data.alignments[1];
        if a == 2 {
            a = i32::from(self.t_current_alignment(d));
        }
        let data = &mut self.d_nodes[d].data;
        if a == 0 {
            data.flags |= crate::model::dimension::flags::MEASURED_SIDE;
        } else {
            data.flags &= !crate::model::dimension::flags::MEASURED_SIDE;
        }
    }

    /// Slot 52 (`activate(a1)`) of the t d node `d`: [`Self::activate_t_curve_length`] for a
    /// `DCM2_t_curve_length_d_node`. O(1).
    ///
    /// # Panics
    ///
    /// For a `DCM2_t_equal_derivative_d_node`: its `activate` (0xaf70b0, the scalar value g node and the ted stars)
    /// has no port.
    pub(crate) fn activate_t_d_node(&mut self, d: Id<DNode>) {
        let kind = self.d_nodes[d].t_d.expect("a t d node has its class").kind;
        match kind {
            TDKind::CurveLength => self.activate_t_curve_length(d),
            TDKind::EqualDerivative => super::t_node_stop(
                "DCM2_t_equal_derivative_d_node::activate (the scalar value g node and the ted stars)",
                0xaf_70b0,
            ),
        }
    }

    /// `DCM2_t_curve_length_d_node::activate(a1)` (slot 52, 0xaf1fd0) of the t d node `d`. O(1).
    ///
    /// 1. `count_dimension(25)` of the global data.
    /// 2. The tcl star: `DCM2_tcl_star(globals, global data, d, unknown_list)` (0xaec740), a star g node
    ///    ([`Self::new_star_g_node`]) with `d` at +552, goes to +328 of `d`.
    /// 3. Three `DCM2_tcl_star_d_node(g, star, system_dimension_list)` (0xaec4a0): star d nodes of the type 25
    ///    ([`Self::new_star_d_node`]) on `tact` (the t node of the first bond), on `toth` (the t node of the second
    ///    bond), and on the curve (+312), then `set_star` (0x9ccec0).
    /// 4. Slot 194 of the star: the base `DCM2_g_node::initialise` (0x5fa9b0, [`Self::initialise_g_node`]).
    /// 5. Slot 39 of each star d node: the base `just_constructed` (0x412f50). Then slot 51 of each:
    ///    `DCM2_star_d_node::initialise(false, a1, false)` (0x9cca40, [`Self::initialise_star_d_node`]).
    /// 6. Slot 58 of `d`: the base `DCM2_d_node::prune(14)` (0x4145f0). The d node has no helper object (+288), and
    ///    its bonds have no t node (+80), thus that is `prune_without_t_nodes(14)` (0x4144f0).
    ///
    /// # Panics
    ///
    /// For a d node with a variable (+128): `DCM2_variable_g_node::replace_variable_v` has no port.
    pub(crate) fn activate_t_curve_length(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        self.partitions[p]
            .global_data
            .count_dimension(ConstraintKind::CURVE_LENGTH.0);
        let star = self.new_star_g_node(p, StarKind::TCurveLength, d);
        if let Some(class) = self.d_nodes[d].t_d.as_mut() {
            class.tcl_star = Some(star);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let curve = self.d_nodes[d].extra[0].expect("a t curve length d node has its curve at +312");
        let ends = [self.bonds[h1].g_node, self.bonds[h2].g_node, curve];
        let list = self.partitions[p].system_dimensions;
        let stars = ends.map(|g| self.new_star_d_node(list, ConstraintKind::CURVE_LENGTH, g, star));
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = stars.map(Some);
        self.initialise_g_node(p, star);
        for x in stars {
            self.just_constructed(x);
        }
        for x in stars {
            self.initialise_star_d_node(x, true);
        }
        assert!(
            !self.dimension_variables.contains_key(&d),
            "DCM2_variable_g_node::replace_variable_v of DCM2_t_curve_length_d_node::activate (0xaf1fd0) comes with \
             task C.1ml"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }
}
