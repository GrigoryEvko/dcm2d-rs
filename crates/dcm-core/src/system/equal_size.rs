//! The resolve and the compute of an equal size g node (`DCM2_equal_size`, `DCM2_equal_dist`, and
//! `DCM2_equal_scalar`, task B.4, part g).
//!
//! The measure of `b4_equal_distance` with `gdb` gives this path of the first solve:
//!
//! 1. `empty_unknown_list` calls `mark_resolved` of the equal size (0x4893f0). It has two active hes nodes and one
//!    freedom, thus its level is 0.
//! 2. The resolve of the free end of the second pair calls `passify_all_active`. Slot 61 (`free_subgraph`, 0x400cc0)
//!    of its internal distance calls `equal_d_resolved` (0x482b00): the hes node becomes passive.
//! 3. `move_supports` of that node calls slot 63 (`move_dependent`, 0x400c20) of the internal distance, which calls
//!    `move_equal_v_dependent` (0x489450) of the equal size. One hes node stays active, thus the equal size resolves:
//!    the internal distance of that hes node becomes passive, and the equal size goes into the resolved list.
//! 4. The compute (`compute_node`) calls `DCM2_equal_scalar::compute` (0x4826d0), which calls `compute_size`
//!    (0x4803e0): the size is the measured distance of the first pair, and the other internal distances get it as
//!    their value.

use dcm_frustum::app::Application;

use super::equal_distance::EqualLink;
use super::nodes::{DNode, GNode};
use super::resolve::RESOLVED;
use super::{Partition, System};
use crate::measure::residual::dm_measured_value;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::numeric::scaling::fixed_type;
use crate::numeric::subdiagram::Subdiagram;

/// Bit 0 of d +296: an identity bond.
const D_IDENTITY: u32 = 1;
/// The resolvable type that `mark_resolved` of an equal size writes into +288 for a chain of equal distances.
const CHAIN_TYPE: i32 = 26;
/// The status that `DCM2_equal_scalar::compute` (0x4826d0) writes after the compute of a resolved equal size.
const COMPUTED: i32 = 13;
/// `CSWTCH_570` (0xb91320): the d status of slot 42 of an EQUAL_DISTANCE d node for the g status 3 thru 11 of its
/// equal size.
const OUTPUT_STATUS: [i32; 9] = [3, 4, 0, 6, 7, 8, 9, 11, 11];

impl<F: Application> System<F> {
    /// `DCM2_equal_dist::mark_resolved(alt, want, prune)` (slot 178, 0x4893f0) and
    /// `DCM2_equal_size::mark_resolved` (0x4891a0). The result is the level, and the resolvable type (+288) of the
    /// node changes. O(b) in the bonds, with a `resolvable` call at most.
    ///
    /// 1. Slot 165 ([`Self::equal_size_resolvable`]) gives the resolvable type. The type 0 gives the level 0.
    /// 2. With one active hes node: 4 if slot 149 (`external_equal_dist`) is null. A size of the application gives 2
    ///    for the solving mode (+2432) 1 or 3, else 6.
    /// 3. With no active hes node and no active bond: 1 if the partition is not in a localising mode
    ///    (`solving_mode_localising`, [`Self::solving_mode_localising`]) or for a size of the application, else 6.
    /// 4. Else slot 262 (`equal_distance_chain_resolvable`, 0x4746f0, [`Self::equal_size_chain_resolvable`]) can give
    ///    the type 26 and the level 1.
    /// 5. Else, with one active bond: 2 if slot 165 (`resolvable(null, null, true, null)`) of the other node of the
    ///    head bond is not 0, else 1. With no other count, one active radius bond (+176) gives 1, because the r node
    ///    has no variable (`DCM2_v_node::variable_g`) in the port. Each other case gives 0.
    ///
    /// The original writes the node into `alt` after step 1, and the caller already has it.
    ///
    /// # Panics
    ///
    /// As [`Self::equal_size_chain_resolvable`].
    pub fn equal_size_mark_resolved(&mut self, g: Id<GNode>) -> i32 {
        let code = self.equal_size_resolvable(g);
        self.g_nodes[g].resolvable_type = code;
        if code == 0 {
            return 0;
        }
        let active = self.equal_size(g).active;
        let bonds = self.g_nodes[g].bond_counts.0[0];
        let external = self.is_external_equal_dist(g);
        if active == 1 {
            if !external {
                return 4;
            }
            let p = self.partition_of(g);
            return if self.partitions[p].mode & !2 == 1 { 2 } else { 6 };
        }
        if active == 0 && bonds == 0 {
            let p = self.partition_of(g);
            return if self.solving_mode_localising(p) && !external {
                6
            } else {
                1
            };
        }
        if self.equal_size_chain_resolvable(g) {
            self.g_nodes[g].resolvable_type = CHAIN_TYPE;
            return 1;
        }
        if bonds == 1 {
            let head = self.bond_lists[self.g_nodes[g].bonds]
                .head()
                .expect("an equal size with one active bond has a head bond");
            let other = self.other_node(head);
            return if self.resolvable_code(other) == 0 { 1 } else { 2 };
        }
        let one_radius = self.g_nodes[g].radius_bonds.is_some() && self.g_nodes[g].radius_bond_counts.0[0] == 1;
        i32::from(one_radius)
    }

    /// Slot 262 of an equal size: `DCM2_equal_dist::equal_distance_chain_resolvable(alt, null, null)` (0x4746f0).
    /// O(b) in the bonds.
    ///
    /// With `solving_for_foa` false (the port has no FOA solve), the counts of `DCM2_equal_size_util` (0x486770) must
    /// give a free node, no active radius bond, and more than two active hes nodes. Then
    /// `DCM2_equal_dist_chain_finder` decides. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals (the util), and for a chain of equal distances: `DCM2_equal_dist_chain_finder`
    /// comes with task B.4 (the type 26).
    #[must_use]
    pub fn equal_size_chain_resolvable(&self, g: Id<GNode>) -> bool {
        let counts = self.equal_size_util_counts(g);
        if counts.free && counts.active_radius <= 0 && counts.active_hes > 2 {
            panic!(
                "DCM2_equal_dist_chain_finder of equal_distance_chain_resolvable (0x4746f0) comes with task B.4 (the \
                 type {CHAIN_TYPE})"
            );
        }
        false
    }

    /// `DCM2_equal_size::resolvable(alt, stack, want, stack2)` (slot 165, 0x489110): 4 if the active hes nodes plus
    /// the rows of the active bonds (`n_constraints(true)`) are not more than the freedoms (+136) of a free node.
    /// Else 0. O(b) in the bonds.
    ///
    /// `active_hes_has_active_parameter_constraint` (0x486a00) returns `false` at once if slot 149
    /// (`external_equal_dist`) of the node is null. Each equal size of the port other than a size of the application
    /// (`DCM2_equal_para` included) has the base slot 149 (0x277400), which gives null. The walk of the hes nodes of a
    /// size of the application is not ported: the function gives `false` for it.
    pub fn equal_size_resolvable(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        let free = if node.fixed == super::nodes::FixedState::FREE {
            i32::try_from(node.freedoms).unwrap_or(i32::MAX)
        } else {
            0
        };
        let active = i32::try_from(self.equal_size(g).active).unwrap_or(i32::MAX);
        let rows = active.wrapping_add(self.n_constraints(g, true));
        if rows > free { 0 } else { 4 }
    }

    /// `DCM2_equal_size::equal_d_resolved(d)` (0x482b00), from slot 61 (`free_subgraph`, 0x400cc0) of an internal
    /// distance `d`: slot 76 of `d` gives its hes node, `DCM2_ap_node::passify` makes it passive, and its +68 gets
    /// the plan sequence counter (+2524) of the system (slot 28 of `d`), which then increases by 1. O(h) in the hes
    /// nodes.
    pub fn equal_d_resolved(&mut self, d: Id<DNode>) {
        let size = self
            .equal_size_of_d(d)
            .expect("an internal distance has its equal size");
        let p = self.partition_of_d(d);
        self.passify_hes(size, d);
        let counter = self.partitions[p].plan_counter;
        self.partitions[p].plan_counter += 1;
        self.equal_size_mut_for_resolve(size).hes_sequence.push((d, counter));
    }

    /// `DCM2_ap_node::passify` (0x61da80) of the hes node of `d` in the equal size `g`: an active hes node goes to the
    /// tail of the list, and the active count (+16) decreases by 1. A passive hes node does not change. O(h).
    fn passify_hes(&mut self, g: Id<GNode>, d: Id<DNode>) {
        let es = self.equal_size_mut_for_resolve(g);
        let k = es
            .hes
            .iter()
            .position(|&x| x == d)
            .expect("the d node has a hes node in its equal size");
        if k >= es.active {
            return;
        }
        es.hes.remove(k);
        es.hes.push(d);
        es.active -= 1;
    }

    /// The data of the equal size `g`, for a change. O(1).
    fn equal_size_mut_for_resolve(&mut self, g: Id<GNode>) -> &mut super::equal_distance::EqualSize {
        self.g_nodes[g]
            .equal_size
            .as_deref_mut()
            .expect("the g node is an equal size (DCM2_equal_size)")
    }

    /// Slot 63 (`DCM2_d_node::move_dependent(U)`, 0x400c20) of an internal distance `d`: slot 369 of its equal size,
    /// `DCM2_equal_size::move_equal_v_dependent(U)` (0x489450). O(h + b).
    ///
    /// The equal size with the status 11 does not change. Else the counts of `DCM2_equal_size_util` (0x486770: the
    /// active hes nodes +1064, the active radius bonds +1068, and the free byte +1076) select the branch:
    ///
    /// - No active hes node: `move_equal_v_dependent_no_hes`.
    /// - One active hes node, no active radius bond, and a free node: `move_equal_v_dependent_one_hes`.
    /// - Else, if slot 165 ([`Self::equal_size_resolvable`]) gives 4, slot 20 (`DCM2_g_node::move_to_list(U, null)`,
    ///   0x5fae20) puts the equal size at the head of U. Then `move_unresolved_hes_ends`.
    ///
    /// Measured with `gdb` in `wide_19533_30`: the equal parameter of a NORMAL of a line and an ellipse has the counts
    /// 2 hes nodes, 1 active hes node, 0 radius bonds, and free, from `move_supports` of the resolve of a geometry.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals (task B.4), and for the panics of the branches.
    pub fn move_equal_v_dependent(&mut self, p: Id<Partition>, d: Id<DNode>, unknown: Id<NodeList<GNode>>) {
        let g = self
            .equal_size_of_d(d)
            .expect("an internal distance has its equal size");
        self.move_equal_v_dependent_of(p, g, unknown);
    }

    /// Slot 369 of the equal size `g` (`DCM2_equal_size::move_equal_v_dependent(U)`, 0x489450): refer to
    /// [`Self::move_equal_v_dependent`]. O(h + b).
    ///
    /// # Panics
    ///
    /// As [`Self::move_equal_v_dependent`].
    pub fn move_equal_v_dependent_of(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if self.s_status(g) == RESOLVED {
            return;
        }
        // The counts +1064, +1068, and +1076 of `DCM2_equal_size_util` (0x486770).
        let counts = self.equal_size_util_counts(g);
        if counts.active_hes == 0 {
            self.move_equal_v_dependent_no_hes(p, g, unknown);
            return;
        }
        if counts.active_hes == 1 && counts.active_radius == 0 && counts.free {
            self.move_equal_v_dependent_one_hes(p, g, unknown);
            return;
        }
        // Slot 165 is the base `DCM2_equal_size::resolvable` (0x489110) for each equal size. The code 4 gives slot 20
        // (`DCM2_g_node::move_to_list(U, null)`, 0x5fae20): the node goes to the head of U. The update of the global
        // data has no effect in the port.
        if self.equal_size_resolvable(g) == 4 {
            crate::model::list::move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        }
        self.move_unresolved_hes_ends(p, g, unknown);
    }

    /// The branch of `move_equal_v_dependent(U)` (0x489450) for one active hes node, no active radius bond, and a free
    /// node (the `DCM2_equal_size_util` counts 1, 0, and 1). The equal size has no identicals in the port, thus the
    /// loop over the identicals (slot 174 of each node until the g node of the hes node) does not run. O(h + b).
    ///
    /// If slot 165 ([`Self::equal_size_resolvable`]) gives 4:
    ///
    /// 1. `suspend_graph_depths` (no state in the port), then the array +536 gets the active hes node.
    /// 2. The d node of the hes node gets slot 29 (`set_status(11, 0)`) and `make_passive` (0x4077b0). Its hes node
    ///    becomes passive and gets the plan sequence counter (+2524).
    /// 3. If slot 3 (`alias`) of the geometry of an end is 3 (an ellipse or a parametric curve) and slot 13 (`offset_base`) of the node data of the two ends gives
    ///    different nodes: slot 114 of the d node (`set_undo_for_dynamic(false)`).
    /// 4. `resolve_common(R)` (0x902ef0) of the equal size. A PARAMETER_VALUE d node whose p node has a CURVE_LENGTH
    ///    d node with an active first bond calls slot 177 of the solve object of that d node: a named stop.
    /// 5. Slot 177 (`move_now_resolvable_to_unknown_list`) of the graph node of g1 and then of g2 of the d node.
    ///
    /// # Panics
    ///
    /// For the solve object of a CURVE_LENGTH d node (task B.3).
    fn move_equal_v_dependent_one_hes(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if self.equal_size_resolvable(g) != 4 {
            return;
        }
        let first = self.equal_size(g).hes[0];
        self.equal_size_mut_for_resolve(g).defining = Some(vec![first]);
        self.set_d_status(first, RESOLVED);
        self.make_passive(first);
        self.equal_d_resolved(first);
        let ends = self.equal_ends_of(first);
        if ends
            .iter()
            .any(|&x| self.geometry(x).kind.class_alias() == GeometryKind::ELLIPSE)
            && self.offset_root(ends[0]) != self.offset_root(ends[1])
        {
            self.set_v_undo_for_dynamic(super::nodes::VNode::D(first), false);
        }
        self.chain_resolve_common(p, g);
        if self.d_nodes[first].kind == ConstraintKind::PARAMETER_VALUE
            && let Some(pn) = self.equal_para_pnode(first)
        {
            let owner = self.bonds[self.p_nodes.nodes[pn].bond].d_node;
            let h = self.d_nodes[owner].bonds[0];
            assert!(
                self.d_nodes[owner].kind != ConstraintKind::CURVE_LENGTH || self.bonds[h].passive,
                "slot 177 of the solve object of a CURVE_LENGTH d node in move_equal_v_dependent (0x489450) comes \
                 with task B.3"
            );
        }
        for x in ends {
            let graph = self.my_set(x).unwrap_or(x);
            self.move_now_resolvable_to_unknown_list(p, graph, unknown);
        }
    }

    /// The loop of `move_equal_v_dependent(U)` (0x489450, the decompiled lines from `LABEL_10`): for each active hes
    /// node of `g`, from the head, if the graph nodes (`DCM2_h_node::graph_node`, 0x61db60) of the two ends of its d
    /// node are not resolved (`DCM2_s_node::resolved`, 0x9d6ff0: the status 6 thru 15), slot 177
    /// (`move_now_resolvable_to_unknown_list`) of the two graph nodes, g1 first. The loop reads the active count again
    /// after each hes node. O(h) in the hes nodes, with two `resolvable` calls for each.
    fn move_unresolved_hes_ends(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        let mut k = 0;
        while k < self.equal_size(g).active {
            let d = self.equal_size(g).hes[k];
            let [g1, g2] = self.equal_ends_of(d).map(|x| self.my_set(x).unwrap_or(x));
            if !self.g_resolved(g1) && !self.g_resolved(g2) {
                self.move_now_resolvable_to_unknown_list(p, g1, unknown);
                self.move_now_resolvable_to_unknown_list(p, g2, unknown);
            }
            k += 1;
        }
    }

    /// The branch of `move_equal_v_dependent(U)` (0x489450) with no active hes node in `DCM2_equal_size_util` (+1064
    /// is 0, the decompiled lines from `LABEL_30`). O(r) in the radius bonds.
    ///
    /// If slot 165 ([`Self::equal_size_resolvable`]) gives 4: the array +536 gets the active hes nodes (none), and
    /// `resolve_common(R)` (0x902ef0) puts the equal size into the resolved list with the status 11. Then, with one
    /// active radius bond (+176), its r node gets slot 157 (`DCM2_r_node::resolve`, 0x942ae0: the status 11) and slot
    /// 63 ([`Self::r_move_dependent`]). Measured with `gdb` in `wide_19971_30`: the size of an EQUAL with a
    /// DISTANCE_SIZE_VALUE r node gets this call from `passify_all_active` of the resolve of a point.
    ///
    /// # Panics
    ///
    /// For no active radius bond and one active bond: slot 181 (`passify_all_active`) and slot 176 (`move_supports`)
    /// of the equal size come with task C.1ez.
    fn move_equal_v_dependent_no_hes(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if self.equal_size_resolvable(g) != 4 {
            return;
        }
        self.equal_size_mut_for_resolve(g).defining = Some(Vec::new());
        self.chain_resolve_common(p, g);
        let node = &self.g_nodes[g];
        if let Some(list) = node.radius_bonds
            && node.radius_bond_counts.0[0] == 1
        {
            let head = self.radius_bond_lists[list]
                .head()
                .expect("a radius bond list with one active bond has a head");
            let r = self.radius_bonds[head].r_node;
            self.r_resolve(r);
            self.r_move_dependent(p, r, unknown);
            return;
        }
        assert!(
            self.g_nodes[g].bond_counts.0[0] != 1,
            "passify_all_active and move_supports of an equal size with one bond in move_equal_v_dependent (0x489450) \
             come with task C.1ez"
        );
    }

    /// `DCM2_equal_scalar::compute(args)` (slot 185, 0x4826d0) of an equal size. The result is the success of the
    /// compute. O(h) in the hes nodes.
    ///
    /// 1. A node for which slot 94 (`unmovable`) is true, or with a root that is not −1 and a status that is not 11,
    ///    gives `true` with no change.
    /// 2. With the byte +560 clear: with the incremental byte (2), [`Self::mark_incremental`] (an equal size is not a
    ///    parametric curve or a set, thus only its bit 0 of +488 changes). Then slot 367
    ///    ([`Self::equal_dist_compute_size`], or [`Self::equal_dir_compute_size`] for a `DCM2_equal_dir`). A failure
    ///    with the root −1 (read after slot 367) is a success.
    /// 3. Slot 186 (`DCM2_equal_size::restore_graph`, 0x480320) is the base, thus a node with the status 11 gets slot
    ///    29 (`set_status(13, 0)`).
    ///
    /// With the byte +560 (a size of the application, or a size made in a localised mode): the root −1 gives `true`,
    /// with the status 13 for the status 11. Else, without the byte 3 of the arguments, slot 187
    /// (`non_incremental_compute`, 0x47f7c0), then slot 367. With the incremental byte, a transform of the scalar
    /// freedom with |t| more than slot 378 (`accuracy_threshold`, 0x47f880: the linear accuracy) gives
    /// [`Self::mark_incremental`]. Then step 3, and the result of slot 367.
    ///
    /// # Panics
    ///
    /// For the byte +560 of an equal size that is not a `DCM2_equal_dist` (task K.5), and for
    /// `non_incremental_compute` of an array +536 with one hes node (task C.1ez).
    pub fn equal_scalar_compute(&mut self, g: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        if self.equal_size(g).kind.derivative_vector() {
            return self.equal_der_compute(g, args);
        }
        let root = self.g_nodes[g].root_number;
        if self.unmovable(g) || (root != -1 && self.s_status(g) != RESOLVED) {
            return true;
        }
        if self.equal_size(g).scalar_size {
            return self.scalar_size_compute(g, args);
        }
        if args.incremental {
            self.mark_incremental(g);
        }
        // The original reads the root number again after slot 367 (decompiled line 23).
        let computed = match self.equal_size(g).kind {
            super::equal_distance::EqualSizeKind::Dist => self.equal_dist_compute_size(g),
            super::equal_distance::EqualSizeKind::Dir => self.equal_dir_compute_size(g),
            super::equal_distance::EqualSizeKind::Cur => self.equal_cur_compute_size(g),
            super::equal_distance::EqualSizeKind::CurD => self.equal_cur_d_compute_size(g),
            super::equal_distance::EqualSizeKind::Para => self.equal_para_compute_size(g),
            kind => panic!("slot 367 (compute_size) of the equal size {kind:?} comes with task C.1fi"),
        };
        let ok = computed || self.g_nodes[g].root_number == -1;
        if self.s_status(g) == RESOLVED {
            self.set_g_status(g, COMPUTED);
        }
        ok
    }

    /// `DCM2_equal_der::compute(args)` (slot 185, 0x481f30) of a `DCM2_equal_first` or a `DCM2_equal_second`. The result
    /// is the success of the compute. O(h) in the hes nodes, and the relax of slot 192.
    ///
    /// With the byte +550 clear, and different from [`Self::equal_scalar_compute`], no test of `unmovable` and of the
    /// root comes first:
    ///
    /// 1. Slot 186 (`DCM2_equal_size::restore_graph`) is the base, thus a node with the status 11 gets slot 29
    ///    (`set_status(13, 0)`).
    /// 2. With the incremental byte (2), [`Self::mark_incremental`].
    /// 3. Slot 367 ([`Self::equal_der_compute_size`]). A failure with the root −1 is a success.
    ///
    /// # Panics
    ///
    /// For the byte +550 (the localised solve, task K.5), and for the panics of slot 367.
    pub fn equal_der_compute(&mut self, g: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        assert!(
            !self.equal_size(g).scalar_size,
            "the byte +550 of DCM2_equal_der::compute (0x481f30) comes with task K.5"
        );
        if self.s_status(g) == RESOLVED {
            self.set_g_status(g, COMPUTED);
        }
        if args.incremental {
            self.mark_incremental(g);
        }
        self.equal_der_compute_size(g) || self.g_nodes[g].root_number == -1
    }

    /// The branch of [`Self::equal_scalar_compute`] with the byte +560: a size of the application
    /// (`DCM2_external_equal_dist`), or an equal size that its constructor made in a localised solving mode (the
    /// modes 4 and 5, refer to [`Self::new_equal_size`]). O(h) in the hes nodes.
    ///
    /// Slot 367 (`compute_size`) and slot 378 (`accuracy_threshold`, 0x47f880: the linear accuracy) are the slots of
    /// a `DCM2_equal_dist`. Measured with `gdb` in the api session 461 (the `DCM_old_transform_and_eval2_mode` in the
    /// mode 4): the full compute of the drag calls `DCM2_equal_scalar::compute` (0x4826d0) of a `DCM2_equal_dist`
    /// with the byte +560 = 1 and the incremental byte 1, and the node keeps the bit 0 of +488 clear. Thus
    /// `compute_incremental_core` does not compute it again.
    ///
    /// # Panics
    ///
    /// For an equal size of another class with the byte +560 (its slots 367 and 378, task K.5).
    fn scalar_size_compute(&mut self, g: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        use super::equal_distance::EqualSizeKind;
        let kind = self.equal_size(g).kind;
        assert!(
            matches!(kind, EqualSizeKind::External | EqualSizeKind::Dist),
            "the byte +560 of DCM2_equal_scalar::compute (0x4826d0) of the equal size {kind:?} comes with task K.5"
        );
        if self.g_nodes[g].root_number == -1 {
            if self.s_status(g) == RESOLVED {
                self.set_g_status(g, COMPUTED);
            }
            return true;
        }
        if !args.status_only {
            // `DCM2_equal_size::non_incremental_compute` (0x47f7c0): slot 53 of the d node of an array +536 with one
            // hes node.
            self.non_incremental_compute(g);
        }
        let ok = self.equal_dist_compute_size(g);
        if args.incremental {
            let es = self.equal_size(g);
            let t = crate::model::scalar_freedom::transform(&es.transforms, self.globals.apply_state);
            if t.abs() > self.globals.linear_accuracy {
                self.mark_incremental(g);
            }
        }
        if self.s_status(g) == RESOLVED {
            self.set_g_status(g, COMPUTED);
        }
        ok
    }

    /// `DCM2_equal_dist::compute_size()` (slot 367, 0x4803e0) for the paths of the slice. The result is the result of
    /// the measure. O(h) in the hes nodes.
    ///
    /// A node that is not free gives `true` with no change. Else the defining hes node is the first hes node of the
    /// array +536. With no array +536, it is the tail of the hes list if no hes node is active, else the head. An
    /// empty array or an empty list gives `true`. The d node of the defining hes node gets slot 93
    /// (`measure_dimension(&m, 0, 0, 0, 0, 0)`, with no circle root and no help point). The byte +48 of its handler is 1 (the constructor 0x46f120 writes it, and only
    /// `set_same_sign_as_size` changes it), thus the size is m. The scalar freedom and +552 get the size. Then each
    /// other hes node of the list, from the head, gives its d node the value `DCM2_d_node::size` (0x409e20, slot 2
    /// of the handler, 0x46ed70: slot 377 of the equal size).
    ///
    /// The port measures m of two points with [`dm_measured_value`] of the two ends in the present view, as
    /// [`Self::equal_dist_sensible_value`] does. Other ends (a point and a line, for example) take slot 93 of the d
    /// node (`DCM2_d_node::measure_undirected_distance`, 0x40a310).
    ///
    /// Before the hes nodes: with one active radius bond (+176), the size is slot 95 of its r node (`solved_value`),
    /// and the scalar freedom and +552 get it, with the result `true`. With one active bond, the size comes from the
    /// other end of the bond (slot 268, then slot 377).
    ///
    /// # Panics
    ///
    /// For an equal size with one active bond (task B.4), for a defining d node of an offset tree (task B.4), and for
    /// the panics of the measure (slot 93 of a d node that is not a DISTANCE with no direction).
    pub fn equal_dist_compute_size(&mut self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        if node.fixed != super::nodes::FixedState::FREE {
            return true;
        }
        if let Some(list) = node.radius_bonds
            && node.radius_bond_counts.0[0] == 1
        {
            // One active radius bond: slot 95 of its r node (`solved_value`) is the size.
            let head = self.radius_bond_lists[list]
                .head()
                .expect("a radius bond list with one active bond has a head");
            let size = self.r_solved_value(self.radius_bonds[head].r_node);
            let state = self.globals.apply_state;
            let es = self.equal_size_mut_for_resolve(g);
            es.set_value_in(state, size);
            es.size = size;
            return true;
        }
        assert!(
            node.bond_counts.0[0] != 1,
            "the bond path of DCM2_equal_dist::compute_size (0x4803e0) comes with task B.4"
        );
        let es = self.equal_size(g);
        let first = match &es.defining {
            Some(array) => array.first().copied(),
            // No array +536 (0x480480): the tail of the hes list (the hes node +24 of the head) with no active hes
            // node, else the head.
            None if es.active == 0 => es.hes.last().copied(),
            None => es.hes.first().copied(),
        };
        let Some(d) = first else {
            return true;
        };
        let ends = self.equal_ends_of(d);
        let two_points = ends.iter().all(|&x| self.geometry(x).kind == GeometryKind::POINT);
        let measured = if two_points && self.d_nodes[d].kind == ConstraintKind::DISTANCE {
            let values = ends.map(|x| self.view_value(x));
            let angular = self.globals.resolutions.angular;
            dm_measured_value(ConstraintKind::DISTANCE, &values[0], &values[1], angular)
        } else {
            // Slot 93 of another DISTANCE: `measure_undirected_distance` (0x40a310) with the help points of the data.
            assert!(
                self.d_nodes[d].flags & 4 == 0,
                "the measure of compute_size (0x4803e0) of a d node of an offset tree (measure_offset_dimension of slot \
                 93, 0x415ac0) comes with task B.4"
            );
            // The decompiled lines 79 thru 97: a3 is 1 if the circle root +244 is not 0 or the data has a help point,
            // and the two ends are not two lines.
            let node = &self.d_nodes[d];
            let lines = ends.iter().all(|&x| self.geometry(x).kind == GeometryKind::LINE);
            let signed = (node.circle_roots[1] != 0 || node.data.help_points.contains(&true)) && !lines;
            if signed {
                let (ok, m) = self.internal_distance_signed_measure_flag(d, false);
                ok.then_some(m)
            } else {
                self.measure_undirected_distance(d)
            }
        };
        let size = measured.unwrap_or(0.0);
        let state = self.globals.apply_state;
        let es = self.equal_size_mut_for_resolve(g);
        es.set_value_in(state, size);
        es.size = size;
        for x in es.hes.clone() {
            if x != d {
                self.d_nodes[x].data.set_value(size);
            }
        }
        measured.is_some()
    }

    /// `DCM2_equal_dist::dynamic_root_update()` (0x4878a0): with a root of 0 or more, `DCM2_dynamic_root_update` of
    /// the d node of each hes node of the list, from the head, that is not the defining hes node
    /// (`DCM2_equal_size::defining`, 0x487770, the first node of the array +536). O(h).
    pub fn equal_dist_dynamic_root_update(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].root_number < 0 {
            return;
        }
        let es = self.equal_size(g);
        let defining = es.defining.as_ref().and_then(|v| v.first().copied());
        for d in es.hes.clone() {
            if Some(d) != defining {
                self.d_dynamic_root_update(d);
            }
        }
    }

    /// Slot 43 (`set_output_status(s)`, 0xb854d0) of an EQUAL_DISTANCE d node with its slot 42
    /// (`DCM2_equal_dimension_d_node::compute_output_status`, 0x465970): the base status is
    /// `DCM2_worse_d_node_status(+216, s)`. If the equal size (+336) is not null, slot 97 (`dcm_status`) of the equal
    /// size gives g. For g from 3 thru 11, `CSWTCH_570[g − 3]` (0xb91320) gives a d status, else `D_UNKNOWN` (0).
    /// +216 becomes the worse status of that status and the base status. O(1).
    pub fn set_equal_distance_output_status(&mut self, d: Id<DNode>, s: i32) {
        let base = super::statuses::worse_d_node_status(self.d_nodes[d].status, s);
        let status = match self.equal_size_of_d(d) {
            None => base,
            Some(size) => self.equal_size_output_status(size, base),
        };
        self.d_nodes[d].status = status;
    }

    /// The step of slot 42 of a d node with an equal size `size`: slot 97 (`dcm_status`) of the equal size gives g, and
    /// for g from 3 thru 11 the table (`CSWTCH_570`, 0xb91320, and its copy `CSWTCH_486`, 0xb91200, for an equal
    /// derivative d node) gives a d status, else `D_UNKNOWN` (0). The result is the worse status of that status and
    /// `base`. O(1).
    pub(crate) fn equal_size_output_status(&self, size: Id<GNode>, base: i32) -> i32 {
        let g = self.dcm_status(size);
        let mapped = usize::try_from(g - 3)
            .ok()
            .and_then(|k| OUTPUT_STATUS.get(k).copied())
            .unwrap_or(0);
        super::statuses::worse_d_node_status(mapped, base)
    }

    /// `DCM2_equal_dimension_d_node::satisfied(a1, a2, a3)` (slot 107, 0x462f00) of an EQUAL_DISTANCE d node with
    /// its two internal distances (+344 and +352): `true` if L (manager globals +88) is more than
    /// [`Self::equal_distance_delta`]. O(1).
    ///
    /// Without the two internal distances (before slot 89, or after the clean-up of the d node), the result is
    /// `true` if slot 259 ([`Self::d_model_satisfied`]) gives a status more than 2 that is not 5. Measured with `gdb`
    /// in the CAD model of the seed 24743: the `DCM_fix` of step 125 cleans up the d node (+344 and +352 are null), and
    /// the `DCM_evaluate` of step 126 calls `satisfied` with no `prepare_for_resolve`.
    ///
    /// # Panics
    ///
    /// For the stops of the delta and of slot 259.
    #[must_use]
    pub fn equal_distance_satisfied(&self, d: Id<DNode>) -> bool {
        self.equal_distance_satisfied_option(d, 0)
    }

    /// [`Self::equal_distance_satisfied`] with the option of slot 107: the delta gets `option != 1` (0x462f2b) as
    /// its argument `correct`. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::equal_distance_satisfied`].
    #[must_use]
    pub fn equal_distance_satisfied_option(&self, d: Id<DNode>, option: i32) -> bool {
        if !matches!(
            self.d_nodes[d].equal,
            Some(super::equal_distance::EqualLink::Owner { .. })
        ) {
            let status = self.d_model_satisfied(d);
            return status > 2 && status != 5;
        }
        // `comisd L, |delta|` with `setnbe` (0x462f39): a NaN gives false, as `>` in Rust.
        self.globals.resolutions.linear > self.equal_distance_delta_with(d, option != 1)
    }

    /// `DCM2_equal_dimension_d_node::distance_delta(true)` (0x462a70): refer to [`Self::equal_distance_delta_with`].
    ///
    /// # Panics
    ///
    /// As [`Self::equal_distance_delta_with`].
    #[must_use]
    pub fn equal_distance_delta(&self, d: Id<DNode>) -> f64 {
        self.equal_distance_delta_with(d, true)
    }

    /// `DCM2_equal_dimension_d_node::distance_delta(correct)` (0x462a70) of the two internal distances d1 (+344) and
    /// d2 (+352) of the EQUAL_DISTANCE `d`. O(1).
    ///
    /// 1. m1 and m2 are slot 93 of d1 and d2 (`measure_dimension(&m, correct, true, false, null, null)`,
    ///    [`Self::internal_distance_signed_measure`]).
    /// 2. If d1 or d2 is between two points (two ends of the type 0), m1 and m2 lose their signs (the mask
    ///    `xmmword_B872C0`).
    /// 3. If d1 or d2 is passive (slot 106), m1 and m2 lose their signs.
    /// 4. Unless d1 and d2 both have a half space (`DCM2_d_node::half_space_set`, 0x40e730): if d1 or d2 is between a
    ///    circle (the type 2 or 12) and a point, m1 and m2 lose their signs.
    /// 5. The flag 0x20 of the data of `d` and slot 21 of the manager (`configuring_state`) give the first test: if d1
    ///    or d2 has a half space, m1 and m2 keep their signs. Else, if the d node of the defining hes node
    ///    (`DCM2_equal_size::defining`, 0x487770) is d1 or d2, they lose their signs.
    /// 6. The result is |m1 − m2|.
    ///
    /// For two internal distances of points, the result is `| |m1| − |m2| |`: the port measures each pair of points
    /// with [`dm_measured_value`] of the ends in the present view.
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE d node before slot 89 (task B.4), and for the panics of
    /// [`Self::internal_distance_signed_measure`].
    #[must_use]
    pub fn equal_distance_delta_with(&self, d: Id<DNode>, correct: bool) -> f64 {
        let Some(super::equal_distance::EqualLink::Owner { internal, .. }) = self.d_nodes[d].equal else {
            panic!("satisfied (0x462f00) of an EQUAL_DISTANCE d node before slot 89 (slot 259) comes with task B.4");
        };
        let angular = self.globals.resolutions.angular;
        let kinds = internal.map(|x| self.equal_ends_of(x).map(|e| self.geometry(e).kind.0));
        let [mut m1, mut m2] = internal.map(|x| {
            let ends = self.equal_ends_of(x);
            if ends.iter().all(|&e| self.geometry(e).kind == GeometryKind::POINT) {
                let values = ends.map(|e| self.view_value(e));
                dm_measured_value(ConstraintKind::DISTANCE, &values[0], &values[1], angular).unwrap_or(0.0)
            } else {
                self.internal_distance_signed_measure(x, correct)
            }
        });
        let unsign = |m1: &mut f64, m2: &mut f64| {
            *m1 = m1.abs();
            *m2 = m2.abs();
        };
        if kinds.iter().any(|k| k[0] == 0 && k[1] == 0) {
            unsign(&mut m1, &mut m2);
        }
        if internal.iter().any(|&x| self.d_passive(x)) {
            unsign(&mut m1, &mut m2);
        }
        let half_space = internal.map(|x| self.d_nodes[x].data.half_spaces != [0, 0]);
        let circle = |k: i32| matches!(k, 2 | 12);
        let circle_point = |k: [i32; 2]| (circle(k[0]) && k[1] == 0) || (k[0] == 0 && circle(k[1]));
        if !(half_space[0] && half_space[1]) && kinds.iter().any(|&k| circle_point(k)) {
            unsign(&mut m1, &mut m2);
        }
        if !(half_space[0] || half_space[1]) {
            let size = self.equal_size_of_d(internal[0]);
            let defining = size.and_then(|s| self.equal_size(s).defining.as_ref().and_then(|v| v.first().copied()));
            if defining.is_some_and(|x| internal.contains(&x)) {
                unsign(&mut m1, &mut m2);
            }
        }
        (m1 - m2).abs()
    }

    /// Slot 93 of an internal distance `x` with the sign of `measure_undirected_distance(&m, correct, true, false,
    /// null, null)` (0x40a310). O(1).
    ///
    /// 1. With `correct`, slot 95 (`solved_value`) gives the target t. Else t is 0.0. The decompiled text shows the
    ///    target 0.0, but xmm0 keeps the result of slot 95 from 0x40a33c to the store at 0x40a372.
    /// 2. m is `DCM2_dm_distance(&m, g1, g2, data, circle_root(1), correct, t)` of the bond geometries, with the data
    ///    of slot 170. A flag `false` keeps the measure of the call.
    ///
    /// Measured with `gdb` in the `matrix` session of the seed 4350 (the first `distance_delta` with `correct`): the
    /// internal distance of the point 1 and the circle 2 with the root 6 gives m = 2.5950881036793274, the target (the
    /// far side of the circle). Without `correct`, the same internal distance gives 2.4115579165478791 (the near side).
    /// 3. With a circle end (the type 2 or 12): a minimum-distance root r (+244) gives |m|. If r is a minimum-distance
    ///    root that is not 0 and not the measured root r0 (`DCM2_dimension_data::dm_circle_root(0)`), with the circle
    ///    signs (s1, s2) of r and (t1, t2) of r0: if each circle end k has sk + tk = 0, m changes its sign.
    /// 4. With no circle end: |m|. Two lines take the root test of slot 60: with the roots kept
    ///    (`DCM2_preserve_full_root_information`), m changes its sign if `set_root_number(1)` changes `root(1)` of the
    ///    data (the root of `DCM2_rigid_set_g_root` of the first bond, [`Self::rigid_set_g_root_data`]). Else, if
    ///    `DCM2_dimension_root_changed(g1, g2, data, 1)` (0x2b8580, [`super::dynamic_root::dimension_root_changed`]),
    ///    m changes its sign.
    /// 5. If `DCM2_dm_factorisable_chirality` (0x38d890) is false (two points) and the data has the flag 0x10000, m
    ///    changes its sign.
    ///
    /// # Panics
    ///
    /// For two lines of an offset tree (task B.4), and for the panics of the measure and of the root test.
    #[must_use]
    pub fn internal_distance_signed_measure(&self, x: Id<DNode>, correct: bool) -> f64 {
        self.internal_distance_signed_measure_flag(x, correct).1
    }

    /// [`Self::internal_distance_signed_measure`] with the flag of `DCM2_dm_distance`, the result of slot 93. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::internal_distance_signed_measure`].
    #[must_use]
    pub fn internal_distance_signed_measure_flag(&self, x: Id<DNode>, correct: bool) -> (bool, f64) {
        // `pxor xmm0` at 0x40a312, then slot 95 at 0x40a33c: xmm0 keeps the result of slot 95 until the store at
        // 0x40a372, which gives the target of `DCM2_dm_distance`. Thus the target is the solved value with `correct`,
        // else 0.0.
        let target = if correct { self.solved_value(x) } else { 0.0 };
        let node = &self.d_nodes[x];
        let [e1, e2] = self.equal_ends_of(x);
        let (b1, b2) = (self.bond_geometry(e1), self.bond_geometry(e2));
        let globals = self.bond_globals();
        let root = node.circle_roots[1];
        let (measured, mut m) = crate::measure::correct_points::dm_distance_with_globals(
            &b1,
            &b2,
            &node.data,
            root,
            correct,
            target,
            &globals,
            self.point_tolerances(),
        );
        let [k1, k2] = [e1, e2].map(|e| self.geometry(e).kind.0);
        let circle = [k1, k2].map(|k| matches!(k, 2 | 12));
        let r = crate::measure::roots::CircleRoot(root);
        if circle[0] || circle[1] {
            if r.is_minimum_distance() {
                m = m.abs();
            }
            let r0 = self.dm_circle_root(x, false);
            if r.is_minimum_distance() && r0.0 != root && root != 0 {
                let [s1, s2, _] = r.signs();
                let [t1, t2, _] = r0.signs();
                if (!circle[0] || s1 + t1 == 0) && (!circle[1] || s2 + t2 == 0) {
                    m = -m;
                }
            }
        } else {
            m = m.abs();
            let changed = if k1 == 1 && k2 == 1 {
                // `DCM2_preserve_full_root_information` keeps the roots, `root(1)` of the data before and after slot
                // 60 (`set_root_number(1)`, 0x4013c0: the reference 1 keeps the apply state, then `DCM2_g_g_root`
                // of the first bond), and the destructor writes the kept roots back. A DISTANCE of an offset tree
                // takes the other path of `DCM2_g_g_root`.
                assert!(
                    node.flags & 4 == 0,
                    "the root test of two lines of an offset internal distance in measure_undirected_distance \
                     (0x40a310) comes with task B.4"
                );
                let before = node.data.root(1);
                let after = self
                    .rigid_set_g_root_data(node.bonds[0])
                    .map_or(before, |data| data.root(1));
                before != after
            } else {
                super::dynamic_root::dimension_root_changed(&b1, &b2, &node.data, 1, globals)
            };
            if changed {
                m = -m;
            }
        }
        let points = k1 == 0 && k2 == 0;
        if points && node.data.flags & crate::model::dimension::flags::NEGATE_POINT_DISTANCE != 0 {
            m = -m;
        }
        (measured, m)
    }

    /// The part of `DCM2_equal_dimension_d_node::erase` (slot 21, 0x465530) before the base `DCM2_d_node::erase`.
    /// O(n) in the application d nodes of g3 and g4.
    ///
    /// 1. The object at +360 gets its slot 21, and +360 becomes null. The measure of `b4_equal_distance` sees an
    ///    object there at the delete. The port does not keep it, and its erase sends no callback.
    /// 2. The d node is not in `system_dimension_list` (slot 129), thus `remove_application_d_node` takes it from
    ///    the list of application d nodes of g3 (+312, slot 176 `eq_dist_gn3`) and then of g4 (+320, slot 177).
    ///
    /// # Panics
    ///
    /// If the d node has no g3 or g4.
    pub(crate) fn erase_equal_distance_links(&mut self, d: Id<DNode>) {
        let [Some(g3), Some(g4)] = self.d_nodes[d].extra else {
            panic!("an EQUAL_DISTANCE d node has g3 and g4 at +312 and +320");
        };
        for g in [g3, g4] {
            self.g_nodes[g].app_d_nodes.retain(|&x| x != d);
        }
    }

    /// `DCM2_equal_dimension_d_node::reset_for_compute(a1)` (slot 189, 0x4658e0) of an EQUAL_DISTANCE d node: the
    /// base function (0x3fe9c0), then slot 17 of the dimension data (`reset_help_points(false, a1)`) again, and slot 17 of
    /// the internal dimension data (+328). The base steps are in `reset_d_statuses`. Slot 17 has no effect with no
    /// help point and with the roots kept, as in the base function. O(1).
    ///
    /// # Panics
    ///
    /// For a help point in the dimension data or in the internal dimension data (task G.7).
    pub fn equal_distance_reset_for_compute(&self, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        let internal = node.internal.as_ref().map_or([false; 2], |data| data.help_points);
        assert!(
            !node.data.help_points.contains(&true) && !internal.contains(&true),
            "slot 17 of the dimension data with a help point in DCM2_equal_dimension_d_node::reset_for_compute \
             (0x4658e0) comes with task G.7"
        );
    }

    /// Slot 2 of the equal distance handler of an internal distance `d` (`DCM2_equal_distance_handler::size`,
    /// 0x46ed70): slot 377 of the equal size (`DCM2_equal_scalar::size`, 0x480350, +552 with the byte +560 clear).
    /// The byte +48 of the handler is 1, thus the sign does not change. `DCM2_d_node::size` (0x409e20) and
    /// `solved_value` (0x400f60) give this value. O(1).
    ///
    /// # Panics
    ///
    /// If `d` has no equal size.
    #[must_use]
    pub fn equal_distance_handler_size(&self, d: Id<DNode>) -> f64 {
        let g = self
            .equal_size_of_d(d)
            .expect("an internal distance has its equal size");
        self.equal_scalar_size(g)
    }

    /// Slot 377 of an equal size `g` (`DCM2_equal_scalar::size`, 0x480350): +552 with the byte +560 clear, else
    /// `DCM2_scalar_freedom::value(true)`. O(1).
    ///
    /// The byte +560 is set for a size of the application and for an equal size that its constructor made in a
    /// localised mode. The slot 377 of a size of the application (`DCM2_external_equal_dist::size`, 0x4be4a0) calls
    /// `size_start_value` only with the manager globals byte +146, which is 0 in the port: thus it is the base
    /// function.
    ///
    /// # Panics
    ///
    /// If `g` is not an equal size, and for a `DCM2_equal_der`, which has no slot 377 (a path of the original that
    /// reads the size of an equal size of the types 21 and 22 is not in the port).
    #[must_use]
    pub fn equal_scalar_size(&self, g: Id<GNode>) -> f64 {
        let es = self.equal_size(g);
        if es.kind == super::equal_distance::EqualSizeKind::External {
            return es.value_in(self.globals.apply_state);
        }
        assert!(
            !es.kind.derivative_vector(),
            "slot 377 (size) of the DCM2_equal_der of an EQUAL_FIRST_DERIVATIVE or an EQUAL_SECOND_DERIVATIVE comes \
             with task C.1fo"
        );
        if es.scalar_size {
            return es.value_in(self.globals.apply_state);
        }
        es.size
    }

    /// `DCM2_g_node::resolve_coupled_equal_distances(stack, R, U)` (0x902fd0) with the resolve of the equal sizes, for
    /// the stack of `resolvable` in the sequence of the pushes. O(s²) in the stack, plus the resolves.
    ///
    /// The bonds of the stack from its top whose d nodes are internal equal distances go onto a local stack. With
    /// one such bond or none, the function does nothing. Else for each item of the local stack from its top, with E
    /// its equal size (slot 274 of the d node): if E has not the status 11, the count is 1 plus the number of the
    /// next items whose equal size has the identity class (+144, more than 0) of E. If the count is the number of
    /// active hes nodes of `DCM2_equal_size_util(E)` (+1064), E gets `i_am_resolved(false)` (0x482bc0, the array
    /// +536 of the active hes nodes) and slot 174 ([`Self::equal_dist_resolve`]).
    ///
    /// # Measured (`gdb` in `x2_comsol_mirror`, n = 5367)
    ///
    /// The point cn 16 has the internal distances cn 294 and cn 293 of one equal size, with the status 1 and the
    /// identity class 5. The count is 2, the util counts 2 active hes nodes, and the equal size resolves. The second
    /// item then finds the status 11.
    ///
    /// # Panics
    ///
    /// Where [`Self::equal_dist_resolve`] panics, and for an equal size with identicals (`DCM2_equal_size_util`, task
    /// B.4).
    pub fn resolve_coupled_equal_distances_in(
        &mut self,
        p: Id<Partition>,
        stack: &[Id<super::nodes::Bond>],
        unknown: Id<NodeList<GNode>>,
    ) {
        let sizes: Vec<Id<GNode>> = stack
            .iter()
            .map(|&h| self.bonds[h].d_node)
            .filter(|&d| self.an_internal_equal_distance(d))
            .map(|d| {
                self.equal_size_of_d(d)
                    .expect("an internal equal distance has its equal size (slot 274)")
            })
            .collect();
        if sizes.len() <= 1 {
            return;
        }
        for (i, &e) in sizes.iter().enumerate() {
            if self.s_status(e) == RESOLVED {
                continue;
            }
            let class = self.g_nodes[e].identity_class;
            let same = sizes[i + 1..]
                .iter()
                .filter(|&&x| {
                    let c = self.g_nodes[x].identity_class;
                    c > 0 && c == class
                })
                .count();
            if self.equal_size_util_counts(e).active_hes == 1 + same {
                let es = self.equal_size(e);
                let active = es.hes[..es.active].to_vec();
                self.equal_size_mut_for_resolve(e).defining = Some(active);
                self.equal_dist_resolve(p, e, unknown);
            }
        }
    }

    /// `DCM2_equal_dist::resolve(R, U, D)` (slot 174, 0x482250) of the equal size `g`: with the resolvable type 26
    /// and slot 263, else `DCM2_equal_size::resolve(R, U, D)` (0x4820e0). The result of the original is 1. O(b) in the
    /// bonds of `g`.
    ///
    /// 1. `resolve_common(R)` (0x902ef0, `chain_resolve_common`).
    /// 2. With one active hes node, a new array +536 with the flag 1, `suspend_graph_depths`, the plan sequence
    ///    counter of the hes node, and the slots 56 (`make_readout`, [`Self::d_make_readout`]) and 85
    ///    (`move_supports`, [`Self::d_move_supports`]) of its d node.
    /// 3. Slot 181 (`passify_all_active`, 0x904990), slot 173 (`resolve_internal`, 0x8fed20), and slot 176 (the base
    ///    `move_supports`, 0x287580). The base calls slot 6 of the node data (+120). Measured in `x2_comsol_mirror` (n
    ///    = 5367): the vtable of the equal size has 0x904990, 0x8fed20, and 0x287580 at these slots, and slot 6 of its
    ///    node data is `DCM2_g_node_data::move_supports` (0x90e690).
    ///
    /// # Panics
    ///
    /// For the resolvable type 26 (slot 263): task B.4. Also for the panics of [`Self::d_make_readout`].
    pub fn equal_dist_resolve(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        assert!(
            self.g_nodes[g].resolvable_type != 26,
            "slot 263 in DCM2_equal_dist::resolve (0x482250) of the resolvable type 26 comes with task B.4"
        );
        self.chain_resolve_common(p, g);
        if self.equal_size(g).active == 1 {
            // The array +536 of the active hes nodes with the flag 1, `suspend_graph_depths` (no state in the port),
            // and the plan sequence counter (+2524) in the +68 of the hes node, which stays active.
            let first = self.equal_size(g).hes[0];
            self.equal_size_mut_for_resolve(g).defining = Some(vec![first]);
            let counter = self.partitions[p].plan_counter;
            self.partitions[p].plan_counter += 1;
            self.equal_size_mut_for_resolve(g).hes_sequence.push((first, counter));
            self.d_make_readout(p, first);
            self.d_move_supports(p, first, unknown);
        }
        self.passify_all_active(g);
        self.resolve_internal(g);
        self.move_supports(p, g, unknown);
    }

    /// The two g nodes of the bonds of `d`: g1 (`graph_node(d +120)`) and g2 (its pair bond). O(1).
    fn equal_ends_of(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node)
    }

    /// `DCM2_equal_size::defining()` (0x487770): the defining hes node of the equal size `g`, as its d node
    /// (`DCM2_hes_node::dimension_node`, 0x486490), or `None`. O(h + b) in the hes nodes and the bonds of `g`.
    ///
    /// `DCM2_equal_size_util` (0x486770) stacks `g` and its identicals (`stack_all_identicals`). An equal size gives
    /// no defining hes node if one of these conditions is true:
    ///
    /// - The root (`root_number`) is −1.
    /// - Slot 94 (`unmovable`) is true.
    /// - The radius bond list (+176) has an active bond.
    /// - The hes list (+528) has an active hes node.
    /// - The array +536 does not have exactly one hes node.
    ///
    /// Else the hes node of the array +536 is the result. With no array +536, the result is the tail of the hes list
    /// if the two bonds of its d node have the same passive state (+52). An empty hes list gives `None`.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals (task B.4).
    #[must_use]
    pub fn equal_size_defining(&self, g: Id<GNode>) -> Option<Id<DNode>> {
        let identical = self
            .active_bonds(g)
            .iter()
            .any(|&h| self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0);
        assert!(
            !identical,
            "DCM2_equal_size_util (0x486770) of an equal size with identicals comes with task B.4"
        );
        let node = &self.g_nodes[g];
        let radius = node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0;
        let es = self.equal_size(g);
        if node.root_number == -1 || self.unmovable(g) || radius || es.active != 0 {
            return None;
        }
        let Some(array) = es.defining.as_ref() else {
            // The tail of the hes list (the hes node +24 of the head), if the two bonds of its d node (slot 65,
            // `actual_d_node`) have the same passive state (+52).
            let &tail = es.hes.last()?;
            let [h1, h2] = self.d_nodes[tail].bonds;
            return (self.bonds[h1].passive == self.bonds[h2].passive).then_some(tail);
        };
        match array[..] {
            [x] => Some(x),
            _ => None,
        }
    }

    /// The d node of the hes node before the hes node of `x` in the circular hes list (+528) of the equal size `g`:
    /// the hes node +24. `DCM2_node::move_to_tail` (0x7307d0) uses +16 as the next node and +24 as the previous node.
    /// For the head, the previous node is the tail. O(h) in the hes nodes.
    ///
    /// # Panics
    ///
    /// If `x` has no hes node in the list.
    fn hes_before(&self, g: Id<GNode>, x: Id<DNode>) -> Id<DNode> {
        let hes = &self.equal_size(g).hes;
        let k = hes
            .iter()
            .position(|&y| y == x)
            .expect("the defining hes node is in the hes list");
        hes[(k + hes.len() - 1) % hes.len()]
    }

    /// The equal size of a d node with a helper object (+288): the equal distance handler of an internal distance, or
    /// the equal derivative handler of an internal d node of an equal derivative. `None` for a d node with no helper
    /// object. O(1).
    ///
    /// # Panics
    ///
    /// For an EQUAL_DISTANCE d node: the port does not read its +288 (task B.4).
    fn helper_equal_size(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        match self.d_nodes[d].equal {
            None => None,
            Some(
                EqualLink::Handler { size, .. }
                | EqualLink::Derivative { size, .. }
                | EqualLink::Parameter { size, .. },
            ) => Some(size),
            Some(EqualLink::Owner { .. }) => {
                panic!(
                    "the helper object (+288) of an EQUAL_DISTANCE d node in a transient bond slot comes with task B.4"
                )
            }
        }
    }

    /// `DCM2_d_node::make_active()` (slot 53, 0x3ff160) of an internal distance: the first bond (+120) and then its
    /// pair (h +64) become active ([`Self::activate_bond`]). O(1).
    pub(crate) fn make_active_internal(&mut self, d: Id<DNode>) {
        let h1 = self.d_nodes[d].bonds[0];
        self.activate_bond(h1);
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        self.activate_bond(h2);
    }

    /// `DCM2_d_node::restore_subgraph()` (slot 62, 0x402820). O(h + b) in the hes nodes and the bonds of the equal
    /// size.
    ///
    /// A d node with a helper object (+288) gets its equal size (slot 77) and the defining hes node X of that size
    /// ([`Self::equal_size_defining`]). If the hes node before X in the circular hes list (+24 of X) is the hes node
    /// of `d`, slot 53 (`make_active`) of the d node of X runs. Each other d node does not change.
    ///
    /// Measured in `b4_comsol`: the compute of the point 4 restores the internal distance (1, 4). The defining hes
    /// node is that of the internal distance (1, 2), thus the two bonds of the internal distance (1, 2) become active
    /// at the head of the bond lists of the points 1 and 2.
    pub fn restore_subgraph(&mut self, d: Id<DNode>) {
        // Slot 62 of a renormalised d node (0x402240) activates the bonds of the defining member of its ring.
        if self.split_nodes.renormalised.contains_key(&d) {
            if let Some(x) = self.renormalised_transient_member(d) {
                self.make_active_internal(x);
            }
            return;
        }
        let Some(size) = self.helper_equal_size(d) else {
            return;
        };
        let Some(x) = self.equal_size_defining(size) else {
            return;
        };
        if self.hes_before(size, x) == d {
            self.make_active_internal(x);
        }
    }

    /// `DCM2_d_node::passify_transient_bonds()` (slot 271, 0x400d80). O(h + b) in the hes nodes and the bonds of the
    /// equal size.
    ///
    /// If `d` has a helper object (+288) and its hes node is the defining hes node of its equal size, the first bond
    /// (+120) and then its pair become passive ([`Self::passify_bond`]). Each other d node does not change.
    pub fn d_passify_transient_bonds(&mut self, d: Id<DNode>) {
        // Slot 271 of a renormalised d node (0x401c40) passifies the bonds of the defining member of its ring.
        let d = if self.split_nodes.renormalised.contains_key(&d) {
            let Some(x) = self.renormalised_transient_member(d) else {
                return;
            };
            x
        } else {
            let Some(size) = self.helper_equal_size(d) else {
                return;
            };
            if self.equal_size_defining(size) != Some(d) {
                return;
            }
            d
        };
        let h1 = self.d_nodes[d].bonds[0];
        self.passify_bond(h1);
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        self.passify_bond(h2);
    }

    /// `DCM2_d_node::activate_transient_bonds()` (slot 272, 0x4027a0). O(h + b) in the hes nodes and the bonds of the
    /// equal size.
    ///
    /// If `d` has a helper object (+288) and its hes node is the defining hes node of its equal size, slot 53
    /// (`make_active`) of `d` runs. Each other d node does not change.
    ///
    /// Slot 272 of a renormalised d node is `DCM2_renormalise_d_node::activate_transient_bonds`, which is the same
    /// code as its `restore_subgraph` (0x402240, one symbol for the two names): the bonds of the defining member of
    /// its ring become active. Measured with `gdb` in the CAD seed 10862: `set_failing_statuses_post_evaluate`
    /// activates the renormalised bonds of the two split children through this slot, and the walk of
    /// `stack_computed_supports` then goes through them.
    pub fn d_activate_transient_bonds(&mut self, d: Id<DNode>) {
        if self.split_nodes.renormalised.contains_key(&d) {
            self.restore_subgraph(d);
            return;
        }
        let Some(size) = self.helper_equal_size(d) else {
            return;
        };
        if self.equal_size_defining(size) == Some(d) {
            self.make_active_internal(d);
        }
    }

    /// `DCM2_g_node::restore_subgraphs()` (slot 187, 0x8fc7c0), which `DCM2_g_node::compute` (0x8fdd60) calls first
    /// if the byte +3 of its arguments is 0. O(b · (h + b)) in the bonds of `g` and of the equal sizes.
    ///
    /// The walk starts at the head of the bond list of `g`. Each bond gives its d node to [`Self::restore_subgraph`].
    /// Then the walk goes to the next bond. The walk stops after k bonds, with k the active count (+16), which the
    /// original reads again after each bond. Slot 187 of a scalable g node is its own
    /// ([`Self::scalable_restore_subgraphs`], 0x35c910).
    ///
    /// # Panics
    ///
    /// If the list has fewer bonds than its active count.
    pub fn restore_subgraphs(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].scalable.is_some() {
            self.scalable_restore_subgraphs(g);
            return;
        }
        if self.g_nodes[g].affine.is_some() {
            self.affine_restore_subgraphs(g);
            return;
        }
        if self.g_nodes[g].equally_local_pair.is_some() {
            self.elp_restore_subgraphs(g);
            return;
        }
        let list = self.g_nodes[g].bonds;
        let mut h = self.bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].bond_counts.0[0] {
            let cur = h.expect("the bond list has its active bonds");
            self.restore_subgraph(self.bonds[cur].d_node);
            h = self.bonds[cur].links.next();
            i += 1;
        }
    }

    /// The walk of `DCM2_g_node::passify_transient_bonds()` (slot 213, 0x5f0f30) and `activate_transient_bonds()`
    /// (slot 214, 0x5f0f80): the active bonds of `g` from the head, with the active count read one time. The next
    /// bond is read before the slot of the d node runs. O(b) in the bonds of `g`.
    fn transient_walk(&mut self, g: Id<GNode>, slot: fn(&mut Self, Id<DNode>)) {
        let list = self.g_nodes[g].bonds;
        let mut h = self.bond_lists[list].head();
        for _ in 0..self.g_nodes[g].bond_counts.0[0] {
            let cur = h.expect("the bond list has its active bonds");
            h = self.bonds[cur].links.next();
            slot(self, self.bonds[cur].d_node);
        }
    }

    /// `DCM2_g_node::passify_transient_bonds()` (slot 213, 0x5f0f30): slot 271 ([`Self::d_passify_transient_bonds`])
    /// of the d node of each active bond of `g`. O(b · (h + b)) in the bonds of `g` and of the equal sizes.
    pub fn g_passify_transient_bonds(&mut self, g: Id<GNode>) {
        self.transient_walk(g, Self::d_passify_transient_bonds);
    }

    /// `DCM2_g_node::activate_transient_bonds()` (slot 214, 0x5f0f80): slot 272
    /// ([`Self::d_activate_transient_bonds`]) of the d node of each active bond of `g`. O(b · (h + b)) in the bonds of
    /// `g` and of the equal sizes.
    pub fn g_activate_transient_bonds(&mut self, g: Id<GNode>) {
        self.transient_walk(g, Self::d_activate_transient_bonds);
    }

    /// `DCM2_subdiagram_pre_solve::solve_external_equal_dists()` (0x86d980), the first step of
    /// `DCM2_subdiagram_pre_solve::execute` (0x871360). O(f) in the fixed neighbours of `s`.
    ///
    /// If the dword +212 of the types tables of the partition (+2400) is not 0, the walk of the fixed neighbours goes
    /// from `numericg(−1)` to `numericg(−f)`, thus from the first record of [`Subdiagram::fixed`]. Slot 149
    /// (`external_equal_dist`) of each g node gives a `DCM2_external_equal_dist` or null. For such a node that is not
    /// unmovable (slot 94 with 0), [`Self::equal_dist_sensible_value`] gives v, `DCM2_equal_scalar::set_size(v)`
    /// (0x47fe40) writes the scalar freedom and +552, and each member that is an equal scalar (slot 268) with a fixed
    /// component 0 that has the same `ng_comp(0)` as the fixed neighbour also gets `set_size(v)`.
    ///
    /// Slot 149 of each other g node is the base function 0x277400, which gives null. An equal size of an
    /// EQUAL_DISTANCE (`DCM2_equal_dist`) does not override it. Only the partition `add_g` (0x650250) of the
    /// geometry type 11 makes a `DCM2_external_equal_dist` (0x4be340). The dword +212 is the count of the type 11 of
    /// `count_geometry`. The slot 268 of each equal size of the port gives the node itself.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_dist_sensible_value`].
    pub fn solve_external_equal_dists(&mut self, s: &Subdiagram) {
        let p = self.subdiagram_partition(s);
        if self.partitions[p].global_data.distance_sizes == 0 {
            return;
        }
        for f in &s.fixed {
            if !self.is_external_equal_dist(f.node) || self.unmovable(f.node) {
                continue;
            }
            let v = self.equal_dist_sensible_value(f.node);
            self.equal_scalar_set_size(f.node, v);
            for r in &s.g {
                let scalar = self.g_nodes[r.node].equal_size.is_some();
                if scalar && fixed_type(r, 0) != 0 && r.owners.first() == f.owners.first() {
                    self.equal_scalar_set_size(r.node, v);
                }
            }
        }
    }

    /// `DCM2_equal_scalar::set_size(v)` (0x47fe40): `set_value(v, false)` of the scalar freedom and +552 = v. O(1).
    pub(crate) fn equal_scalar_set_size(&mut self, g: Id<GNode>, v: f64) {
        let state = self.globals.apply_state;
        let es = self.equal_size_mut(g);
        es.set_value_in(state, v);
        es.size = v;
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::{COMPUTED, RESOLVED};
    use crate::compute::ComputeArgs;
    use crate::model::arena::Id;
    use crate::model::kinds::GeometryKind;
    use crate::model::list::nodes_of;
    use crate::model::view::ApplyState;
    use crate::numeric::subdiagram::{NumericG, Subdiagram};
    use crate::system::System;
    use crate::system::equal_distance::EqualLink;
    use crate::system::equal_distance::tests::{B4, model};
    use crate::system::nodes::Geometry;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::statuses::EQUAL_SCALAR_UNDERDEFINED;
    use crate::system::test_app::TestApp;

    /// The model of `b4_equal_distance` after slot 89: the system, the equal size, the two internal distances, and
    /// the EQUAL_DISTANCE d node.
    pub(crate) fn prepared() -> (System<TestApp>, Id<GNode>, [Id<DNode>; 2], Id<DNode>) {
        let (mut s, _, _, d) = model(B4, &[0, 2]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { size, internal }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        (s, size, internal, d)
    }

    #[test]
    fn the_last_active_hes_node_resolves_the_equal_size() {
        let (mut s, size, internal, _) = prepared();
        let main = s.main;
        assert_eq!(s.equal_size_resolvable(size), 0, "two active hes nodes and one freedom");
        assert_eq!(s.equal_size_mark_resolved(size), 0);
        s.partitions[main].plan_counter = 5;
        s.equal_d_resolved(internal[1]);
        let es = s.equal_size(size);
        assert_eq!((es.active, es.hes.clone()), (1, vec![internal[0], internal[1]]));
        assert_eq!(es.hes_sequence, vec![(internal[1], 5)]);
        assert_eq!(s.equal_size_mark_resolved(size), 4);
        let unknown = s.partitions[main].unknown;
        s.move_equal_v_dependent(main, internal[1], unknown);
        let es = s.equal_size(size);
        assert_eq!(es.active, 0);
        assert_eq!(es.defining, Some(vec![internal[0]]));
        assert_eq!(es.hes_sequence, vec![(internal[1], 5), (internal[0], 6)]);
        assert_eq!(s.s_status(size), RESOLVED);
        assert!(
            s.bonds[s.d_nodes[internal[0]].bonds[0]].passive,
            "make_passive of the defining d node"
        );
        let resolved = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].resolved);
        assert_eq!(resolved, vec![size]);
        assert_eq!(s.g_nodes[size].sequence, 7);
        // A resolved equal size does not change again.
        s.move_equal_v_dependent(main, internal[0], unknown);
        assert_eq!(s.partitions[main].plan_counter, 8);
    }

    #[test]
    fn the_compute_measures_the_defining_pair_and_gives_the_size_to_the_other_pair() {
        let (mut s, size, internal, d) = prepared();
        let main = s.main;
        s.equal_d_resolved(internal[1]);
        let unknown = s.partitions[main].unknown;
        s.move_equal_v_dependent(main, internal[1], unknown);
        let args = ComputeArgs {
            normal_pass: true,
            transform_propagation: true,
            incremental: false,
            status_only: false,
        };
        assert!(s.equal_scalar_compute(size, &args));
        let root10 = d3u::maths::sqrt(10.0);
        assert_eq!((s.equal_size(size).size, s.equal_size(size).value), (root10, root10));
        assert_eq!(s.d_nodes[internal[1]].data.value(), root10);
        assert_eq!(s.s_status(size), COMPUTED);
        s.equal_dist_dynamic_root_update(size);
        let delta = (root10 - d3u::maths::sqrt(4.25)).abs();
        assert_eq!(s.equal_distance_delta(d), delta);
        assert!(!s.equal_distance_satisfied(d));
        s.equal_distance_reset_for_compute(d);
        // A compute of a node that is not resolved and has a root does not change the size.
        s.g_nodes[size].root_number = 0;
        s.set_g_status(size, 1);
        s.equal_size_mut_for_resolve(size).size = 1.0;
        assert!(s.equal_scalar_compute(size, &args));
        assert_eq!(s.equal_size(size).size, 1.0);
    }

    /// An equal size that its constructor makes in a localised mode (the mode 4 of the partition) has the byte +560:
    /// slot 377 reads the scalar freedom, and the compute with the incremental byte marks the node only for a
    /// transform more than the linear accuracy (the path of `DCM2_equal_scalar::compute` with the byte +560, measured
    /// in the api session 461). Without the localised mode, the incremental byte always marks the node.
    #[test]
    fn an_equal_size_of_a_localised_mode_reads_its_scalar_freedom() {
        let args = ComputeArgs {
            normal_pass: true,
            transform_propagation: true,
            incremental: true,
            status_only: true,
        };
        let compute = |mode: i32| {
            let (mut s, _, _, d) = model(B4, &[0, 2]);
            let main = s.main;
            s.partitions[main].mode = mode;
            s.process_equal_distance_constraints(main);
            let Some(EqualLink::Owner { size, internal }) = s.d_nodes[d].equal else {
                panic!("slot 89 gave the d node its equal size");
            };
            s.equal_d_resolved(internal[1]);
            let unknown = s.partitions[main].unknown;
            s.move_equal_v_dependent(main, internal[1], unknown);
            assert!(s.equal_scalar_compute(size, &args));
            (s, size)
        };
        let (s, size) = compute(4);
        let es = s.equal_size(size);
        assert!(
            es.scalar_size,
            "the constructor writes a_localised_solving_mode into the byte +560"
        );
        let state = s.globals.apply_state;
        assert_eq!(s.equal_scalar_size(size), es.value_in(state));
        let t = crate::model::scalar_freedom::transform(&es.transforms, state);
        assert_eq!(s.g_nodes[size].flags & 1 != 0, t.abs() > s.globals.linear_accuracy);
        let (s, size) = compute(0);
        assert!(!s.equal_size(size).scalar_size);
        assert_eq!(
            s.g_nodes[size].flags & 1,
            1,
            "the incremental byte marks the node with no byte +560"
        );
    }

    #[test]
    fn the_output_status_of_the_equal_distance_takes_the_status_of_the_equal_size() {
        let (mut s, size, _, d) = prepared();
        s.d_nodes[d].status = 11;
        s.set_g_status(size, 11);
        s.set_equal_distance_output_status(d, 11);
        assert_eq!(
            s.d_nodes[d].status, 11,
            "the g status 11 gives the d status 11 thru CSWTCH_570"
        );
        s.set_g_status(size, 5);
        s.set_equal_distance_output_status(d, 11);
        assert_eq!(s.d_nodes[d].status, super::super::statuses::worse_d_node_status(0, 11));
    }

    #[test]
    fn the_erase_takes_the_equal_distance_from_the_application_d_nodes_of_g3_and_g4() {
        let (mut s, _, _, d) = prepared();
        let [Some(g3), Some(g4)] = s.d_nodes[d].extra else {
            panic!("the d node has g3 and g4");
        };
        assert!(s.g_nodes[g3].app_d_nodes.contains(&d) && s.g_nodes[g4].app_d_nodes.contains(&d));
        s.erase_equal_distance_links(d);
        assert!(!s.g_nodes[g3].app_d_nodes.contains(&d) && !s.g_nodes[g4].app_d_nodes.contains(&d));
        s.clean_up_d_node(d);
        assert_eq!(s.d_nodes[d].equal, None, "slot 37 (0x465510) clears +336 thru +352");
    }

    #[test]
    fn the_solve_resolves_the_free_end_of_the_second_pair_first() {
        let (mut s, g, _, _) = model(B4, &[0, 2]);
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let p = s.partition_list[0];
        let resolved = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].resolved);
        let size = resolved
            .iter()
            .copied()
            .find(|&x| s.g_nodes[x].equal_size.is_some())
            .expect("the equal size is resolved");
        // The measured resolve sequence of the original: 4, the equal size, 2, 3, 1. Each goes to the head.
        assert_eq!(resolved, vec![g[0], g[2], g[1], size, g[3]]);
        // The second `compute_size` (0x4803e0) of the solve measures the defining pair (1, 2) again, after the jiggle
        // of the point 2 in the equal size branch of `DCM2_jiggle_misc` (0x664f50). The original writes
        // 0x400fffffffffffff (measured with `gdb` on `DCM2_dimension_data::set_value`, 0x3849a0). Then
        // `compute_jiggled_from_solved` (0x64b630) gives `set_size(4.0)` (0x47fe40) to the equal size: +552 is
        // 0x400fffffffffffff before the call and 4.0 after it (measured with `gdb` in `b4_equal_distance`).
        let es = s.equal_size(size);
        assert_eq!(
            es.size.to_bits(),
            4.0_f64.to_bits(),
            "the measured size of the original after the compute"
        );
        let Some(&first) = es.defining.as_ref().and_then(|v| v.first()) else {
            panic!("the equal size has its defining hes node");
        };
        assert_eq!(s.equal_distance_handler_size(first).to_bits(), 4.0_f64.to_bits());
        assert_eq!(
            s.solved_value(first).to_bits(),
            4.0_f64.to_bits(),
            "solved_value reads the handler"
        );
    }

    /// The transforms of the scalar freedom and the status of the equal size after the first solve of
    /// `b4_equal_distance`, measured with `gdb` at `DCM2_equal_scalar::set_solved_status` (0xb4be10): the start value,
    /// slot 0 of the compute in the state 4, and slot 1 of the reset of the state 4. The value of the state 13 (slot 2,
    /// the compute in the state 12) is 3.9999999999999996 (0x400fffffffffffff) in the original, after the jiggle of the
    /// point 2 in the equal size branch of `DCM2_jiggle_misc` (0x664f50). The two differences are less than the
    /// threshold, thus the status is 12 and +508 is 0.
    ///
    /// Also measured, but not in this test: in the second solve of the scenario (the distance 5.0), the original and
    /// the port give the transforms [2.9384471871911693, −0.96922359359558463, 2.9384471871911693, 0, 0]. The slot 239
    /// of the equal size runs only in the first solve.
    #[test]
    fn the_solved_status_of_the_equal_size_compares_the_values_of_two_states() {
        let (mut s, _, _, _) = model(B4, &[0, 2]);
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let p = s.partition_list[0];
        let resolved = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].resolved);
        let size = resolved
            .into_iter()
            .find(|&x| s.g_nodes[x].equal_size.is_some())
            .expect("the equal size is resolved");
        let es = s.equal_size(size);
        assert_eq!(es.start_value.to_bits(), 3.030_776_406_404_415_4_f64.to_bits());
        assert_eq!(es.transforms[0].to_bits(), 0.969_223_593_595_584_6_f64.to_bits());
        assert_eq!(es.transforms[1].to_bits(), (-0.0_f64).to_bits());
        let (state_4, state_13) = (ApplyState(4), ApplyState(13));
        assert_eq!(es.value_in(state_4), 4.0);
        assert_eq!(es.value_in(state_13).to_bits(), 0x400f_ffff_ffff_ffff);
        assert_eq!(s.g_nodes[size].s_status, [12, 13, 11]);
        assert_eq!(s.g_nodes[size].underdefined, 0);
        // A difference of the two values more than the threshold, or a NaN, gives 13 and the bits 0x400000.
        s.globals.apply_state = state_4;
        for jiggled in [5.0, f64::NAN] {
            let es = s.equal_size_mut_for_resolve(size);
            es.set_value_in(state_13, jiggled);
            s.equal_scalar_set_solved_status(size, false, state_13);
            assert_eq!(s.s_status(size), 13);
            assert_eq!(s.g_nodes[size].underdefined, EQUAL_SCALAR_UNDERDEFINED);
        }
        s.equal_size_mut_for_resolve(size).set_value_in(state_13, 4.0);
        s.equal_scalar_set_solved_status(size, false, state_13);
        assert_eq!((s.s_status(size), s.g_nodes[size].underdefined), (12, 0));
    }

    /// The measured family of the guard of the prune takes a pair with no fixed end.
    #[test]
    fn the_prune_takes_a_pair_with_no_fixed_end() {
        let (mut s, _, _, _) = model(B4, &[0]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        s.equal_sizes_at_prune_start(main);
    }

    #[test]
    #[should_panic(expected = "reset_for_compute (0x4658e0) comes with task G.7")]
    fn the_reset_for_compute_stops_at_a_help_point() {
        let (mut s, _, _, d) = prepared();
        s.d_nodes[d].data.help_points = [true, false];
        s.equal_distance_reset_for_compute(d);
    }

    /// The model after the resolve of the equal size: the array +536 holds the first internal distance, whose two
    /// bonds are passive. The hes list is [second, first], and the root of the equal size is 0.
    pub(crate) fn resolved() -> (System<TestApp>, Id<GNode>, [Id<DNode>; 2]) {
        let (mut s, size, internal, _) = prepared();
        let main = s.main;
        s.equal_d_resolved(internal[1]);
        let unknown = s.partitions[main].unknown;
        s.move_equal_v_dependent(main, internal[1], unknown);
        s.g_nodes[size].root_number = 0;
        (s, size, internal)
    }

    /// The passive states of the two bonds of a d node.
    fn passive(s: &System<TestApp>, d: Id<DNode>) -> [bool; 2] {
        s.d_nodes[d].bonds.map(|h| s.bonds[h].passive)
    }

    #[test]
    fn the_defining_hes_node_needs_a_root_and_no_active_hes_node() {
        let (mut s, size, internal) = resolved();
        assert_eq!(s.equal_size(size).hes, vec![internal[1], internal[0]]);
        assert_eq!(s.equal_size_defining(size), Some(internal[0]));
        s.g_nodes[size].root_number = -1;
        assert_eq!(s.equal_size_defining(size), None, "the root -1");
        s.g_nodes[size].root_number = 0;
        s.equal_size_mut_for_resolve(size).active = 1;
        assert_eq!(s.equal_size_defining(size), None, "an active hes node");
        s.equal_size_mut_for_resolve(size).active = 0;
        s.equal_size_mut_for_resolve(size).defining = Some(internal.to_vec());
        assert_eq!(s.equal_size_defining(size), None, "two hes nodes in the array +536");
    }

    /// With no array +536, `defining` (0x487770) reads the tail of the hes list: its two bonds must have the same
    /// passive state.
    #[test]
    fn the_defining_hes_node_with_no_array_is_the_tail_of_the_hes_list() {
        let (mut s, size, internal) = resolved();
        s.equal_size_mut_for_resolve(size).defining = None;
        assert_eq!(s.equal_size_defining(size), Some(internal[0]));
        let h = s.d_nodes[internal[0]].bonds[0];
        s.bonds[h].passive = false;
        assert_eq!(s.equal_size_defining(size), None, "the two bonds have different states");
    }

    #[test]
    fn the_restore_of_the_hes_node_before_the_defining_one_activates_the_defining_bonds() {
        let (mut s, _, internal) = resolved();
        assert_eq!(passive(&s, internal[0]), [true, true]);
        s.restore_subgraph(internal[0]);
        assert_eq!(
            passive(&s, internal[0]),
            [true, true],
            "the defining hes node is not before itself"
        );
        s.restore_subgraph(internal[1]);
        assert_eq!(passive(&s, internal[0]), [false, false]);
        let h1 = s.d_nodes[internal[0]].bonds[0];
        let list = s.g_nodes[s.bonds[h1].g_node].bonds;
        assert_eq!(s.bond_lists[list].head(), Some(h1), "the active bond goes to the head");
        s.d_passify_transient_bonds(internal[1]);
        assert_eq!(passive(&s, internal[0]), [false, false], "only the defining d node");
        s.d_passify_transient_bonds(internal[0]);
        assert_eq!(passive(&s, internal[0]), [true, true]);
        s.d_activate_transient_bonds(internal[1]);
        assert_eq!(passive(&s, internal[0]), [true, true], "only the defining d node");
        s.d_activate_transient_bonds(internal[0]);
        assert_eq!(passive(&s, internal[0]), [false, false]);
    }

    #[test]
    fn the_walks_of_a_node_follow_only_its_active_bonds() {
        let (mut s, _, internal) = resolved();
        let end = s.d_nodes[internal[1]]
            .bonds
            .map(|h| s.bonds[h].g_node)
            .into_iter()
            .find(|&g| !s.d_nodes[internal[0]].bonds.iter().any(|&h| s.bonds[h].g_node == g))
            .expect("an end of the second pair only");
        s.restore_subgraphs(end);
        assert_eq!(
            passive(&s, internal[0]),
            [false, false],
            "the restore of the second pair"
        );
        let first = s.bonds[s.d_nodes[internal[0]].bonds[0]].g_node;
        s.g_passify_transient_bonds(first);
        assert_eq!(passive(&s, internal[0]), [true, true]);
        s.g_activate_transient_bonds(first);
        assert_eq!(
            passive(&s, internal[0]),
            [true, true],
            "a passive bond is not in the walk"
        );
    }

    #[test]
    fn the_compute_of_a_node_restores_first_if_it_writes() {
        let (mut s, _, internal) = resolved();
        let end = s.bonds[s.d_nodes[internal[1]].bonds[1]].g_node;
        assert_ne!(s.s_status(end), RESOLVED, "the compute stops after the restore");
        let mut args = ComputeArgs {
            normal_pass: true,
            transform_propagation: true,
            incremental: false,
            status_only: true,
        };
        assert!(s.g_node_compute(end, &args));
        assert_eq!(passive(&s, internal[0]), [true, true], "the byte +3 skips the restore");
        args.status_only = false;
        assert!(s.g_node_compute(end, &args));
        assert_eq!(passive(&s, internal[0]), [false, false]);
    }

    #[test]
    #[should_panic(expected = "the helper object (+288) of an EQUAL_DISTANCE d node")]
    fn the_transient_slots_stop_at_an_equal_distance() {
        let (mut s, _, _, d) = prepared();
        s.restore_subgraph(d);
    }

    /// The resolvable test comes first: three active hes nodes are more than the freedom of the equal size.
    #[test]
    fn the_mark_resolved_of_three_hes_nodes_is_0_with_one_freedom() {
        let (mut s, size, _, _) = prepared();
        s.equal_size_mut_for_resolve(size).active = 3;
        assert_eq!(s.equal_size_mark_resolved(size), 0);
    }

    #[test]
    #[should_panic(expected = "equal_distance_chain_resolvable (0x4746f0)")]
    fn the_mark_resolved_stops_at_a_chain() {
        let (mut s, size, _, _) = prepared();
        s.equal_size_mut_for_resolve(size).active = 3;
        s.g_nodes[size].freedoms = 4;
        s.equal_size_mark_resolved(size);
    }

    /// With no active hes node and no bond, the level is 1 outside a localising mode and 6 in one.
    #[test]
    fn the_mark_resolved_with_no_active_hes_node_reads_the_mode() {
        let (mut s, size, _, _) = prepared();
        s.equal_size_mut_for_resolve(size).active = 0;
        let p = s.partition_of(size);
        s.partitions[p].mode = 1;
        assert_eq!(s.equal_size_mark_resolved(size), 1);
        s.partitions[p].mode = 4;
        assert_eq!(s.equal_size_mark_resolved(size), 6);
    }

    /// `count_active` (0x923070) counts each bond whose d node is an internal equal dimension (+288) in V: the point 2
    /// of `b4_equal_distance` has one bond of an internal distance, thus V is 1 (measured with `gdb` in step 3).
    #[test]
    fn count_active_counts_the_internal_distance_in_v() {
        let (s, _, internal, _) = prepared();
        let g2 = s.bonds[s.d_nodes[internal[0]].bonds[1]].g_node;
        let u = s.resolving_util(g2);
        let internal_bonds = u.bonds.iter().filter(|&&h| internal.contains(&s.bonds[h].d_node));
        assert_eq!(internal_bonds.count(), 1);
        assert_eq!(u.v, 1);
    }

    /// The internal distance of a point and a circle with the root 6 of the `matrix` session 4350 (the first
    /// `distance_delta` with `correct`, measured with `gdb`): the point (0xbf843e5afea9c6a8, 0x400cbad7697a4c8e), the
    /// circle with the centre (−0.0, 3.5) and the radius 2.5033230101136033, and the size 2.5950881036793274 (the
    /// length of the other pair). With `correct`, the target of `DCM2_dm_distance` is the solved value (xmm0 of slot
    /// 95), and the measure is the target 0x4004c2bd8d3c54b9 (the far side). Without it, the measure is
    /// 0x40034adee07fdd43 (the near side).
    #[test]
    fn the_corrected_measure_of_a_point_and_a_circle_takes_the_solved_value_as_the_target() {
        use crate::system::test_app::Shape;
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let point = [
            f64::from_bits(0xbf84_3e5a_fea9_c6a8),
            f64::from_bits(0x400c_bad7_697a_4c8e),
        ];
        s.app.shapes.insert(1, Shape::Point(point));
        s.app
            .shapes
            .insert(2, Shape::Circle([-0.0, 3.5], 2.503_323_010_113_603_3));
        let p3 = [
            f64::from_bits(0xc004_6478_f4d3_45c2),
            f64::from_bits(0x400b_fee2_9dcf_1f7e),
        ];
        let p4 = [
            f64::from_bits(0xbff3_c19a_15ab_ccd8),
            f64::from_bits(0x3ff4_3051_ee99_d167),
        ];
        s.app.shapes.insert(3, Shape::Point(p3));
        s.app.shapes.insert(4, Shape::Point(p4));
        let g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(11, (DType::EqualDistance, 0.0));
        let d = s
            .add_d4(AppPtr::from_addr(11), g[0], g[1], g[2], g[3])
            .expect("an equal distance");
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let Some(EqualLink::Owner { size, internal }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        let target = f64::from_bits(0x4004_c2bd_8d3c_54b9);
        s.equal_size_mut(size).size = target;
        s.d_nodes[internal[0]].circle_roots[1] = 6;
        let (ok, far) = s.internal_distance_signed_measure_flag(internal[0], true);
        assert!(ok);
        assert_eq!(far.abs().to_bits(), target.to_bits());
        let (ok, near) = s.internal_distance_signed_measure_flag(internal[0], false);
        assert!(ok);
        assert_eq!(near.abs().to_bits(), 0x4003_4ade_e07f_dd43);
    }

    /// The equal size of an EQUAL_DISTANCE, as a fixed neighbour, is not a `DCM2_external_equal_dist`: the walk of
    /// `solve_external_equal_dists` passes it and the end of the second pair.
    #[test]
    fn the_external_equal_dists_pass_an_equal_size() {
        let (mut s, size, internal, _) = prepared();
        let end = s.bonds[s.d_nodes[internal[1]].bonds[0]].g_node;
        let mut sub = Subdiagram::new(end, false);
        sub.fixed = vec![NumericG::new(size), NumericG::new(end)];
        s.solve_external_equal_dists(&sub);
    }

    /// A geometry of the type 11 with no size data is not a `DCM2_external_equal_dist`: the walk passes it.
    #[test]
    fn the_external_equal_dists_pass_a_type_11_with_no_size() {
        let (mut s, size, _, _) = prepared();
        let bonds = s.bond_lists.insert(crate::model::list::NodeList::new());
        let geometry = Geometry::new(GeometryKind::DISTANCE_SIZE, dcm_types::AppPtr::NULL, false);
        let external = s.insert_g_node(geometry, bonds);
        let main = s.main;
        s.partitions[main].global_data.distance_sizes = 1;
        let mut sub = Subdiagram::new(size, false);
        sub.fixed = vec![NumericG::new(size), NumericG::new(external)];
        let before = s.equal_size(size).clone();
        s.solve_external_equal_dists(&sub);
        assert_eq!(s.equal_size(size), &before);
    }
}
