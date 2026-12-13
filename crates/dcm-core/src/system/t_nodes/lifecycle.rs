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
    /// For the panics of [`Self::t_lock_help`] and of [`Self::construct_t_star`].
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
        let (from_h, bond) = (data.value_from_h(), data.bond);
        if from_h {
            // `DCM2_g_node::free` (0x5e5510): the fixed state +140 is more than 1.
            let free = self.g_nodes[g].fixed.0 > 1;
            self.t_lock_help(g, !free);
        }
        // The base initialise makes the type classes of the node with `modify_type_classes` (0x5fa9b0, decompiled line
        // 127), before its counts: `make_fixed_parameter` (0x85a5a0) sets the status 1 for its t node.
        if self.modify_type_classes(p) {
            let tt = self.active_tt(p);
            self.create_new_type_classes_of_node(p, g, tt);
        }
        self.initialise_base_g_node(p, g);
        // A fixed node (+140 is 0) counts at +152, and each other node at +148: the port keeps the sum.
        self.partitions[p].global_data.t_nodes += 1;
        if let Some(h) = bond {
            self.construct_t_star(g, h);
        }
    }

    /// `DCM2_t_node::construct_t_star(h)` (0xafed40) of the t node `t` with its bond `h`. O(1).
    ///
    /// A bond whose d node has one of the types 19 thru 22 (the equal derivatives) gets no star. Else:
    ///
    /// 1. A `DCM2_t_star(globals, global data, h, unknown_list)` (0xb2d750): a star g node of the kind
    ///    [`StarKind::T`] ([`Self::new_star_g_node`]) in the partition of `t` (slot 28), with the bond at +552, thus
    ///    with the d node of `h` as its originating d node (`DCM2_t_star::original_d_node`, 0xb2d790). It goes to +536
    ///    of `t`.
    /// 2. Three `DCM2_t_star_d_node(g, star, system_dimension_list)` (0xb2d680): star d nodes of the type 71
    ///    (`T_VALUE`, [`Self::new_star_d_node`]) on the curve (slot 377), on the other g node of the bond (slot 372,
    ///    `other_g_node`, 0xafdbd0: the g node of the pair of `h`), and on `t`. Each one writes the byte +312 = 1,
    ///    which the port does not keep. Then `set_star` (0x9ccec0).
    /// 3. Slot 194 of the star: the base `DCM2_g_node::initialise` (0x5fa9b0, [`Self::initialise_g_node`]).
    /// 4. Slot 39 of each star d node: the base `just_constructed` (0x412f50). Then slot 51 of each:
    ///    `DCM2_star_d_node::initialise(false, true, false)` (0x9cca40, [`Self::initialise_star_d_node`]).
    /// 5. The dword +580 of `t` becomes 0 (not kept).
    ///
    /// # Panics
    ///
    /// With `collect_constraint_loops(2)`: the `DCM2_constraint_loop` "t_node::construct_t_star" has no port.
    pub(crate) fn construct_t_star(&mut self, t: Id<GNode>, h: Id<crate::system::nodes::Bond>) {
        let d = self.bonds[h].d_node;
        if (19..=22).contains(&self.d_nodes[d].kind.0) {
            return;
        }
        let p = self.partition_of(t);
        let star = self.new_star_g_node(p, StarKind::T, d);
        if let Some(data) = self.g_nodes[t].t_node.as_deref_mut() {
            data.star = Some(star);
        }
        let curve = self.t_parametric(t).expect("a t node with a bond has its curve");
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let other = self.bonds[pair].g_node;
        let list = self.partitions[p].system_dimensions;
        let stars = [curve, other, t].map(|g| self.new_star_d_node(list, ConstraintKind::T_VALUE, g, star));
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = stars.map(Some);
        self.initialise_g_node(p, star);
        for x in stars {
            self.just_constructed(x);
        }
        for x in stars {
            self.initialise_star_d_node(x, true);
        }
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the DCM2_constraint_loop \"t_node::construct_t_star\" of construct_t_star (0xafed40) comes with task {}",
            super::TASK
        );
    }

    /// `DCM2_t_node::prune_t_star(reason)` (0xaff130) of the t node `t`: slot 21 of the t star (+536), if any, and
    /// then +536 becomes null. O(b) in the bonds of the star and the bond items of their classes.
    ///
    /// The function also writes the reason to the dword +580. The writers of +580 are `initialise` (0xb02580),
    /// `effectively_fix` (0xb019d0), `original_bond_pruned` (0xaff100), and this function, and the port has no reader
    /// of it, thus the port does not keep it.
    ///
    /// `DCM2_t_star` has no own erase: slot 21 is `DCM2_g_node::erase` (0x5fb5b0). For a star g node its steps are:
    /// slot 21 of the d node (+56) of the head bond of the bond list (+168), until the list is empty (the base erase
    /// of a `DCM2_t_star_d_node`, 0xb2d6d0, is `DCM2_d_node::erase`, 0x414e70, [`Self::erase_between_fixed`], after
    /// the erase of the bond items of its two bonds), then `delete_type_nodes` (0x27e0f0), and the erase of the node
    /// ([`Self::erase_star_g_node`]). The other lists of the g node are empty for a star. The second bond of each
    /// star d node goes to the head of the list of the star, thus the walk erases the star d node on the t node
    /// first, and the star d node on the curve last.
    pub(crate) fn prune_t_star(&mut self, t: Id<GNode>) {
        let star = self.g_nodes[t].t_node.as_deref_mut().and_then(|data| data.star.take());
        let Some(star) = star else {
            return;
        };
        let list = self.g_nodes[star].bonds;
        while let Some(h) = self.bond_lists[list].head() {
            let d = self.bonds[h].d_node;
            let [first, second] = self.d_nodes[d].bonds;
            self.erase_bond_items(second);
            self.erase_bond_items(first);
            self.erase_between_fixed(d);
        }
        self.delete_type_nodes(star);
        self.erase_star_g_node(star);
    }

    /// The t node part of `DCM2_d_node::prune(status)` (slot 58, 0x4145f0) after a prune of the d node `d` by
    /// `prune_without_t_nodes`. O(b) in the bonds of an end and of the t stars.
    ///
    /// `in_parallel_with_dependence(false)` (0x408ab0) of `d` comes first. Then the t node (+80) of the first bond
    /// (+120) and the t node of its pair bond (+64), each with a bond (+528) and a t star (+536):
    ///
    /// - In parallel with a DEPENDENCE: a scalar class with a state other than 0 (`fc_state`, 0xb327a0) gives
    ///   `DCM2_t_node::original_bond_pruned` (0xaff100, [`Self::prune_t_star`]), and the state 0 gives
    ///   `DCM2_t_node::try_to_effectively_fix` (0xb01b20).
    /// - Else `DCM2_internal_warning("Pruning d-node with active-t-star")`, which only writes a text to the error
    ///   stream of the process, and the t star stays.
    ///
    /// # Panics
    ///
    /// For `try_to_effectively_fix`: `compute_from_defining_bond` (0xb00240) and `effectively_fix` (0xb019d0) have no
    /// port. For a t node with no type class (the original reads a null pointer).
    pub(crate) fn prune_active_t_stars(&mut self, d: Id<DNode>) {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        let active = |s: &Self, h: Id<crate::system::nodes::Bond>| {
            s.bonds[h].t_node.filter(|&t| {
                s.g_nodes[t]
                    .t_node
                    .as_deref()
                    .is_some_and(|data| data.bond.is_some() && data.star.is_some())
            })
        };
        if active(self, first).is_none() && active(self, pair).is_none() {
            return;
        }
        let parallel = self.in_parallel_with_dependence(d);
        for h in [first, pair] {
            let Some(t) = active(self, h) else {
                continue;
            };
            if !parallel {
                continue;
            }
            if self.type_classes.class(self.t_class(t)).state == crate::system::type_classes::FcState::Free {
                super::t_node_stop(
                    "DCM2_t_node::try_to_effectively_fix (compute_from_defining_bond and effectively_fix) of \
                     DCM2_d_node::prune",
                    0xb0_1b20,
                );
            }
            self.prune_t_star(t);
        }
    }

    /// `DCM2_t_star_d_node::satisfied(option, a2, a3)` (slot 107, 0xb2d620) of a star d node `d` of a t star:
    /// `DCM2_t_star::satisfied(0x40000)` (0xb2d7f0) of its star. The result is the same for the three star d nodes of
    /// one star. O(p²) in the degree of a spline, plus the relax of the parameter.
    ///
    /// With C the curve (the first star d node, `gact_node`), Q the other node (the second star d node, `goth_node`),
    /// T the t node (the third star d node), and E the dim end of the bond of the star (+552, the bond of T):
    ///
    /// 1. s = `DCM2_dim_end::pn_discon_side` (0x389400) of E: 2 with the bit 0x10 of the flag word +36 clear, else 1
    ///    with the bit 0x20 clear and 0 with it set.
    /// 2. `DCM2_dim_end::help_parameter(&x)` (0x389800): with a help object, `frustum_dimension_parameter` (0x386340)
    ///    gives bit 0 of the flag word +36 as the result, and x = `parameter(true)` of the help object (the manager
    ///    globals byte +146 is clear). With that result and a T that is not fixed (+140 is not 0), step 4 follows.
    /// 3. Else `DCM2_dim_end::dm_relax_parameter(&x, C, Q, null)` (0x392270, then `DCM2_dm_relax_parameter`,
    ///    0x391ac0, [`crate::construct::ellipse::dm_relax_parameter`]) with the data of the d node of E and the first
    ///    end flag of E. A failure gives `false`.
    /// 4. `DCM2_t_node::value_equal_to(DCM2_parameter(s, x))` (0xb00850) of T.
    ///
    /// # Panics
    ///
    /// For a dim end with a help vector (its flag word +36 has no port), and for the panics of the relax and of
    /// [`Self::parameters_within_resolution`].
    pub(crate) fn t_star_satisfied(&self, d: Id<DNode>) -> bool {
        let star = self.star_of_d(d).expect("a t star d node has its star");
        let [first, second, third] = self.star_d_nodes(star);
        let end_node = |x: Id<DNode>| self.bonds[self.d_nodes[x].bonds[0]].g_node;
        let (curve, other, t) = (end_node(first), end_node(second), end_node(third));
        let h = self.g_nodes[t]
            .t_node
            .as_deref()
            .and_then(|x| x.bond)
            .expect("the t node of a t star has its bond");
        let dh = self.bonds[h].d_node;
        let end = usize::from(self.d_nodes[dh].bonds[0] != h);
        let data = &self.d_nodes[dh].data;
        if data.parameters[end].is_none() && data.vectors[end].is_some() {
            super::t_node_stop(
                "the flag word +36 of a help vector end in DCM2_t_star::satisfied",
                0xb2_d7f0,
            );
        }
        let mask = data.parameters[end].map_or(0, |e| e.mask);
        let side = if mask & 0x10 == 0 {
            2
        } else {
            i32::from(mask & 0x20 == 0)
        };
        let state = self.globals.apply_state;
        let solved = data.parameters[end]
            .filter(|e| e.mask & 1 != 0)
            .map(|e| e.help.parameter(state, true));
        let x = match solved {
            Some(x) if self.g_nodes[t].fixed != FixedState::FIXED => x,
            _ => {
                let globals = self.bond_globals();
                let (ok, x) = crate::construct::ellipse::dm_relax_parameter(
                    data,
                    end == 0,
                    &self.bond_geometry(curve),
                    &self.bond_geometry(other),
                    &globals,
                );
                if !ok {
                    return false;
                }
                x
            }
        };
        let g = self.t_parametric(t).expect("a t node has its curve");
        self.parameters_within_resolution(g, self.t_parameter(t), (x, side))
    }

    /// `DCM2_t_curve_length_d_node::satisfied(option, a2, a3)` (slot 107, 0xaf2220) of the t curve length d node `d`.
    /// The three star d nodes of its tcl star (`DCM2_tcl_star_d_node::satisfied`, 0xaec210) call this function of
    /// the d node of the star (slot 279, slot 291 `tcl_star`, then slot 369). O(2^k) in the depth of the halves of
    /// the length.
    ///
    /// 1. v is the value of the variable (+128, `DCM2_variable_g_node::value`, 0xb7d720) or, with no variable,
    ///    `DCM2_dimension_data::value` (0x384310) of the data of `d`.
    /// 2. Slot 92 is `DCM2_t_curve_length_d_node::measured_value`: slot 83 of the geometry of the curve (+312),
    ///    `total_curve_length(t1, t2, &l, true, true, true)` (0x32d5b0), with t1 and t2 slot 382 (`value`) of `tact`
    ///    and `toth`. A failure gives `false`.
    /// 3. The result is L > |v − l| (`comisd` with `seta`), with L the linear resolution (manager globals +88).
    ///
    /// The third flag of slot 83 lets a spline read its length cache (`DCM2_spline::total_curve_length`, 0x32d920).
    /// The cache keeps lengths of the same function for the same two parameters, thus the port computes the length
    /// again (refer to [`crate::numeric::curve_length_row::total_curve_length_with`]).
    ///
    /// # Panics
    ///
    /// For the panics of `total_curve_length`.
    #[must_use]
    pub(crate) fn t_curve_length_satisfied(&self, d: Id<DNode>) -> bool {
        let v = self.v_variable_g(crate::system::nodes::VNode::D(d)).map_or_else(
            || self.d_nodes[d].data.value(),
            |g| self.variable_g_value_in(g, self.globals.apply_state),
        );
        let [tact, toth] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let curve = self.d_nodes[d].extra[0].expect("a t curve length d node has its curve at +312");
        let b = self.bond_geometry(curve);
        let globals = self.bond_globals();
        let (t1, t2) = (self.t_value(tact), self.t_value(toth));
        let Some(l) = crate::numeric::curve_length_row::total_curve_length(&b, &globals, t1, t2) else {
            return false;
        };
        self.globals.resolutions.linear > (v - l).abs()
    }

    /// The t curve length d node of the tcl star of the star d node `d` (+552 of the star), or `None` for a star d
    /// node of a different star. O(1).
    #[must_use]
    pub(crate) fn tcl_star_origin(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        let star = self.star_of_d(d)?;
        let data = self.g_nodes[star].star.as_deref()?;
        (data.kind == StarKind::TCurveLength).then_some(data.origin)
    }

    /// `DCM2_t_node::initialise_after_constraints()` (slot 197, 0xafe380) of the t node `t`. O(1).
    ///
    /// With no start value (+544 is 0, as `initialise` leaves it), slot 367 (`initialise_value`, 0xafddd0): a node whose
    /// value comes from its own bond (slot 375) takes slot 368 (`parameter_value`, [`Self::t_parameter_value`]) in the
    /// present apply state. A node with the bond of a t d node (+600) takes the parameter of its dim end in the apply
    /// state 0, as `initialise_value_from_td` ([`Self::initialise_value_from_td`]), and a node with no bond takes the
    /// value of its geometry in the state 0, its start value. Then the byte +544 becomes 1. The byte +545 (the curve is
    /// regenerating, with no read of the application) is not kept.
    pub(crate) fn t_initialise_after_constraints(&mut self, t: Id<GNode>) {
        let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
        if data.value_set {
            return;
        }
        if !data.value_from_h() {
            self.initialise_value_from_td(t);
            return;
        }
        let value = self.t_parameter_value(t, self.globals.apply_state);
        let data = self.g_nodes[t].t_node.as_deref_mut().expect("a t node has its data");
        data.start = value;
        data.value_set = true;
    }

    /// The dim end of the t node `t` (`DCM2_t_node::dim_end`, 0xb01280): the end of its own bond (+528) for a node whose
    /// value comes from that bond (slot 375), else the end of the bond of its t d node (+600), else `None`. The result
    /// is the d node and the index of the end. O(1).
    pub(super) fn t_dim_end(&self, t: Id<GNode>) -> Option<(Id<DNode>, usize)> {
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
    /// 1. A node that is not fixed with a type class gets slot 44 of its scalar class (`set_fixed_excitation`,
    ///    0xb3d6c0, [`Self::set_scalar_excitation`]).
    /// 2. The short path (a system node, a part child, a lock, or the bit 2 of +32 of the geometry):
    ///    `set_fixed_state(0, 5)` and the lock of the help object for a node that is not fixed, else
    ///    `set_fixed_state(2, 5)` and the unlock.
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
    /// For the panics of [`Self::set_scalar_excitation`] and of [`Self::t_lock_help`].
    pub(crate) fn fix_t_node(&mut self, t: Id<GNode>) {
        let free = self.g_nodes[t].fixed != FixedState::FIXED;
        if free && let Some(class) = self.own_type_class(t) {
            // Slot 44 of the scalar class: `DCM2_scalar_type_class::set_fixed_excitation` (0xb3d6c0).
            self.set_scalar_excitation(class, t, crate::system::type_classes::FcState::Fixed);
        }
        let short = self.t_system(t) || self.part_parent(t) != t || self.fixing_by_lock(t);
        if short {
            let state = if free { FixedState::FIXED } else { FixedState::FREE };
            self.set_fixed_state(t, state, 5);
            self.t_lock_help(t, free);
            return;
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

    /// `DCM2_t_node::freeze(a1)` (slot 91, 0xb033c0) of the t node `t`: a frozen node (+140 is 1) becomes free, and
    /// each other node becomes frozen. The argument is not read. O(1).
    ///
    /// 1. A node with a type class gets `DCM2_type_class::unfreeze` (frozen) or slot 45 of its scalar class (free,
    ///    `set_frozen_excitation`, 0xb3d7b0, [`Self::set_scalar_excitation`]).
    /// 2. The long path (not a system node, its own part parent, and no bit 2 of +32 of the geometry) sends the status
    ///    change, as [`Self::fix_t_node`] does.
    /// 3. The short path: `set_fixed_state(1, 5)` and the dword +28 = 1 of the help object of the dim end for a node
    ///    whose value comes from its bond (slot 375), or `set_fixed_state(2, 5)` and +28 = 0 for a frozen node.
    ///
    /// # Panics
    ///
    /// For the unfreeze of step 1 and the long path of step 2 (task C.1ml).
    pub(crate) fn freeze_t_node(&mut self, t: Id<GNode>) {
        let state = self.g_nodes[t].fixed;
        if let Some(class) = self.own_type_class(t) {
            if state == FixedState::FROZEN {
                super::t_node_stop("DCM2_type_class::unfreeze of DCM2_t_node::freeze", 0xb0_33c0);
            }
            if state == FixedState::FREE {
                // Slot 45 of the scalar class: `DCM2_scalar_type_class::set_frozen_excitation` (0xb3d7b0).
                self.set_scalar_excitation(class, t, crate::system::type_classes::FcState::Frozen);
            }
        }
        if !self.t_system(t) && self.part_parent(t) == t {
            super::t_node_stop(
                "the long path of DCM2_t_node::freeze (a t node that is not a system node)",
                0xb0_33c0,
            );
        }
        let from_h = self.g_nodes[t]
            .t_node
            .as_deref()
            .is_some_and(super::TNodeData::value_from_h);
        let frozen = state == FixedState::FROZEN;
        let next = if frozen { FixedState::FREE } else { FixedState::FROZEN };
        self.set_fixed_state(t, next, 5);
        if from_h {
            self.t_lock_help(t, !frozen);
        }
    }

    /// The part of `DCM2_application_equal_t_node::initialise(a1, a2, a3)` (slot 51, 0xaf79c0) of the d node `d` after
    /// the base `DCM2_d_node::initialise(false, true, false)` (0x414740): the t values of the two t nodes (`tact` and
    /// `toth`, slot 279 of the g nodes of the two bonds). O(m·b) in the classes and the bonds, plus the caches.
    ///
    /// A t node that is not fixed (+140 is not 0) gives +313 = 0 and `DCM2_t_node::make_equal_t_value(tact, toth,
    /// null)` (0xb04690, [`Self::make_equal_t_value`]), which makes or merges the t values of the two t nodes. Two
    /// fixed t nodes give +312 = 1 and +313 = not `DCM2_t_node::value_equal_to` (0xb007c0, [`Self::t_value_equal_to`]).
    /// At the end, slot 58 (`DCM2_d_node::prune(14)`, 0x4145f0): the bonds of the d node have no t node (+80), thus
    /// `prune_without_t_nodes(14)` (0x4144f0).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::make_equal_t_value`] and of [`Self::t_value_equal_to`].
    pub(crate) fn initialise_application_equal_t(&mut self, d: Id<DNode>) {
        let [t1, t2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let fixed = |s: &Self, t: Id<GNode>| s.g_nodes[t].fixed == FixedState::FIXED;
        if !fixed(self, t1) || !fixed(self, t2) {
            if let Some(data) = self.d_nodes[d].app_equal_t.as_mut() {
                data.values_differ = false;
            }
            let _ = self.make_equal_t_value(t1, t2, None);
        } else {
            let differ = !self.t_value_equal_to(t1, t2);
            if let Some(data) = self.d_nodes[d].app_equal_t.as_mut() {
                data.both_fixed = true;
                data.values_differ = differ;
            }
        }
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }

    /// `DCM2_t_equal_derivative_d_node::set_alignment(null)` (slot 258, 0xaf59a0) of the t d node `d`. O(1).
    ///
    /// The ed alignment of the dimension data (its slot, `ed_alignment`). The value 2 takes `current_alignment`
    /// (0xaf56f0): slot 197 (`initialise_after_constraints`, 0xafe380, [`Self::t_initialise_after_constraints`]) of
    /// `tact` and then of `toth` (slot 279 of the g nodes of the two bonds), then [`Self::t_current_alignment`]. The
    /// result 0 sets the flag 0x10 of the data (+120), and each other result clears it.
    ///
    /// # Panics
    ///
    /// For the panics of the two functions.
    pub(crate) fn t_equal_derivative_set_alignment(&mut self, d: Id<DNode>) {
        let mut a = self.d_nodes[d].data.alignments[1];
        if a == 2 {
            for h in self.d_nodes[d].bonds {
                let g = self.bonds[h].g_node;
                if self.g_nodes[g].t_node.is_some() {
                    self.t_initialise_after_constraints(g);
                }
            }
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
    /// `DCM2_t_curve_length_d_node`, and [`Self::activate_t_equal_derivative`] for a `DCM2_t_equal_derivative_d_node`.
    /// O(1), plus the activate of the class.
    ///
    /// # Panics
    ///
    /// For the panics of the two functions.
    pub(crate) fn activate_t_d_node(&mut self, d: Id<DNode>) {
        let kind = self.d_nodes[d].t_d.expect("a t d node has its class").kind;
        match kind {
            TDKind::CurveLength => self.activate_t_curve_length(d),
            TDKind::EqualDerivative => self.activate_t_equal_derivative(d),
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

    /// `DCM2_t_node::clean_up()` (slot 37, 0xb026b0) of the t node `t` with a bond, in step 5 of `clean_up_nodes`.
    /// O(1), plus the erase.
    ///
    /// 1. +536 (the t star), the byte +584, and +592 become null and 0. The star is a node of the unknown list, and
    ///    its own clean up erases it.
    /// 2. The byte +564 (`effectively_fix`, 0xb019d0, sets it) is 0 in the port: `effectively_fix` has no port. Thus
    ///    no `set_fixed_state(2, 5)` and no unlock here.
    /// 3. The base `DCM2_g_node::clean_up` (0x5fb440): the geometry type bit of a t node is in the mask 0xA703800, thus
    ///    no slot 25 of the geometry. Slot 55 (`system(true)`, the base 0x5e4610) of a t node is `true` for its
    ///    internal geometry, thus slot 21: [`Self::erase_t_node`].
    ///
    /// # Panics
    ///
    /// For a t node that is not a system node (the rest of the base clean up has no port here), and for the panics of
    /// [`Self::erase_t_node`].
    pub(crate) fn clean_up_t_node(&mut self, t: Id<GNode>) {
        let data = self.g_nodes[t].t_node.as_deref_mut().expect("a t node has its data");
        data.star = None;
        data.interp_parameter = false;
        data.interp_condition = None;
        assert!(
            self.t_system(t),
            "DCM2_g_node::clean_up (0x5fb440) of a t node that is not a system node comes with task {}",
            super::TASK
        );
        self.erase_t_node(t);
    }

    /// `DCM2_t_node::erase()` (slot 21, 0xb02470) of the t node `t` with a bond. O(1).
    ///
    /// 1. The global data count of the node goes down: +148 for a node that is not fixed (+140 is not 0), else +152.
    ///    The port keeps the sum of the two counts.
    /// 2. The bond (+528) gets null at +80.
    /// 3. A node whose value comes from its bond (slot 375) unlocks the help object of its dim end (+28 = 0).
    /// 4. The t star (+536) gets slot 21, if any, and +536 becomes null ([`Self::prune_t_star`]).
    /// 5. The base `DCM2_g_node::erase` (0x5fb5b0) of a system node: no `erasing` notice, the d nodes of the bonds go
    ///    (the clean up of the system dimension list erased the star d nodes before), `delete_type_nodes` (0x27e0f0),
    ///    and the node and its geometry go.
    ///
    /// The bond of a t node of a system d node (for example the COINCIDENT of an interpolation condition) can be
    /// erased before the t node: the original then writes into freed memory at steps 2 and 3. The port skips the two
    /// writes for an erased bond, because they cannot change a live object.
    ///
    /// # Panics
    ///
    /// For a t node with a bond in its bond list: the erase of its d nodes has no port here.
    pub(crate) fn erase_t_node(&mut self, t: Id<GNode>) {
        let p = self.partition_of(t);
        self.partitions[p].global_data.t_nodes -= 1;
        let bond = self.g_nodes[t].t_node.as_deref().and_then(|data| data.bond);
        if let Some(h) = bond.filter(|&h| self.bonds.get(h).is_some()) {
            self.bonds[h].t_node = None;
            let from_h = self.g_nodes[t]
                .t_node
                .as_deref()
                .is_some_and(super::TNodeData::value_from_h);
            if from_h && self.d_nodes.get(self.bonds[h].d_node).is_some() {
                self.t_lock_help(t, false);
            }
        }
        self.prune_t_star(t);
        let list = self.g_nodes[t].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "DCM2_g_node::erase (0x5fb5b0) of a t node with a bond comes with task {}",
            super::TASK
        );
        self.delete_type_nodes(t);
        crate::model::list::move_to_list(&mut self.g_nodes, &mut self.g_lists, t, None, None);
        let node = self.g_nodes.remove(t).expect("the t node is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }
}
