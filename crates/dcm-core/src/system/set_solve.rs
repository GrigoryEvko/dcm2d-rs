//! The resolve and the compute of a set g node with no member (task C.1ev): slot 165 (`resolvable`), slot 178
//! (`mark_resolved`), slot 174 (`resolve`), and slot 185 (`compute`) of `DCM2_set_g_node`, `DCM2_scalable_set_g_node`,
//! and `DCM2_ani_scalable_set_g_node`.
//!
//! The functions of the original walk the member list (slot 26) at each step: the depths, the statuses, the passive
//! bonds, the supports, and the transforms of the members. A set with members stops by name, because the set solvers
//! of the members (`split_off_set`, `compute_set`, and the scaling bonds) have no port here.
//!
//! The compute of a bi-scalable set is numeric: a `DCM2_scalable_set_subdiagram` (task C.1fg) with the set as its
//! only member.

use dcm_frustum::app::Application;

use super::nodes::{FixedState, GNode, VNode};
use super::set_node::SetKind;
use super::{Partition, System};
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::TStatus;
use crate::numeric::subdiagram::{NumericG, NumericV, Subdiagram};
use crate::resolve::s_index::SIndexCase;

/// The option 10210: `compute_set` of a scalable set fixes its scaling centre geometry for the compute.
pub(super) const SCALING_CENTRE_OPTION: i32 = 10210;
/// The scaling centre code 1 (+688): the application gave no centre, thus `deduce_scaling_centre` (0x734a70) can
/// select a member as the centre (+680).
pub(super) const DEDUCED_CENTRE_CODE: i32 = 1;
/// The option 10350: `scale_disallowed` of a uni-scalable set lets a negative scale through.
const NEGATIVE_UNI_SCALE_OPTION: i32 = 10350;
/// The option 10370 (`FBI_NEGATIVE_SCALING1`): `scale_disallowed` of a bi-scalable set lets a negative first scale
/// through.
const NEGATIVE_BI_SCALE_1_OPTION: i32 = 10370;
/// The option 10380 (`FBI_NEGATIVE_SCALING2`): `scale_disallowed` of a bi-scalable set lets a negative second scale
/// through.
const NEGATIVE_BI_SCALE_2_OPTION: i32 = 10380;

/// The internal status `RESOLVED`.
const RESOLVED: i32 = 11;
/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;
/// Bit 1 of the flag word +488 of a scalable set: the equal parameter pruner of `mark_resolved` (0x731dd0) acted.
const PRUNER_ACTED: u32 = 2;

impl<F: Application> System<F> {
    /// Stop for a set with members in the solve of a set g node.
    fn assert_set_has_no_members(&self, g: Id<GNode>, function: &str, address: u32) {
        assert!(
            self.set_members(g).is_empty(),
            "{function} ({address:#x}) of a set with members comes with task C.1ev"
        );
    }

    /// Slot 165 of a set g node (`resolvable(alt, null, true, null)`): the code. O(1).
    ///
    /// The internal status 2 gives 0. A set with no member gives 4: the rigid set (`DCM2_set_g_node::resolvable`,
    /// 0x95f4e0) also writes the case 4 into its s index, and the scalable set (0x733250) and the anisotropically
    /// scalable set (0x276190) do not. A set with members goes to [`Self::rigid_set_resolvable`],
    /// [`Self::scalable_set_resolvable`], or [`Self::ani_scalable_set_resolvable`].
    ///
    /// # Panics
    ///
    /// Where the functions of a set with members panic.
    pub(crate) fn set_resolvable(&mut self, g: Id<GNode>) -> i32 {
        self.stop_at_marked_partition(g, "DCM2_set_g_node::resolvable", 0x95_f4e0);
        if self.g_status(g) == 2 {
            return 0;
        }
        if !self.set_members(g).is_empty() {
            return match self.app_set_data(g).kind {
                SetKind::Rigid => self.rigid_set_resolvable(g),
                SetKind::Scalable => self.scalable_set_resolvable(g),
                SetKind::UniScalable | SetKind::BiScalable => self.ani_scalable_set_resolvable(g),
            };
        }
        if self.app_set_data(g).kind == SetKind::Rigid {
            self.set_s_index_case(g, SIndexCase::LARGE);
        }
        4
    }

    /// Slot 178 of a set g node (`mark_resolved(alt, want, prune)`): the level. O(1).
    ///
    /// - A rigid set (0x95bf60): the code of slot 165 goes into +288, and the level is 1 for a code that is not 0.
    /// - A scalable set (0x731dd0): bit 1 of +488 goes, the code goes into +288, and a code that is not 0 writes the
    ///   case 4 into the s index and gives 1. The code 0 with `prune` looks for a spline member (the type 5, from the
    ///   head) for the equal parameter pruner: with no spline member, the result is 0.
    /// - A uni- or a bi-scalable set (0x275150): the code goes into +288. The code 23 gives 2, and each other code that
    ///   is not 0 writes the case 4 into the s index and gives 1.
    ///
    /// # Panics
    ///
    /// For the equal parameter pruner of a spline member (`DCM2_equal_para_pruner::run(1)`, 0x46a700), and where
    /// [`Self::set_resolvable`] panics.
    pub(crate) fn set_mark_resolved(&mut self, g: Id<GNode>, prune: bool) -> i32 {
        let kind = self.app_set_data(g).kind;
        if kind == SetKind::Scalable {
            self.g_nodes[g].flags &= !PRUNER_ACTED;
        }
        let code = self.set_resolvable(g);
        self.g_nodes[g].resolvable_type = code;
        if code == 0 {
            assert!(
                kind != SetKind::Scalable
                    || !prune
                    || self.set_members(g).iter().all(|&m| self.geometry(m).kind.0 != 5),
                "the equal parameter pruner of a spline member of a scalable set (DCM2_scalable_set_g_node::\
                 mark_resolved, 0x731dd0) comes with task C.1jd"
            );
            return 0;
        }
        match kind {
            SetKind::Rigid => 1,
            _ if code == 23 => 2,
            _ => {
                self.set_s_index_case(g, SIndexCase::LARGE);
                1
            }
        }
    }

    /// Slot 174 of a set g node (`resolve(R, U, D)`) with the code 4 of a set with no member. The result is `true`.
    /// O(1).
    ///
    /// 1. `process_complete_resolve` (0x960330): `set_root_number(0)` (the roots get 0). The other steps act on the
    ///    members.
    /// 2. A scalable set: `create_scaling_bonds` (0x73bcc0) acts on the bonds of the members.
    /// 3. `DCM2_g_node::resolve_common(R)` (0x902ef0): the node goes to the head of the resolved list, gets the next
    ///    plan sequence number and the status 11. `remove_depth` acts only on a node with a depth.
    /// 4. Slot 173 (`DCM2_set_g_node::resolve_internal`, 0x963440): the base `resolve_internal`, then the members.
    /// 5. The between-fixed bonds and slot 176 (`move_supports`) act on the members.
    /// 6. A uni- or a bi-scalable set (0x2751a0): slot 75 (`set_undo_for_dynamic(false, false, true)`, 0x964820). The
    ///    members get it first, then the base function clears bit 0 of the geometry byte +372 (slot 41). The split sets
    ///    of `stack_all_split_sets` (0x604bf0) are only the set itself, which the loop skips.
    ///
    /// A uni- or a bi-scalable set takes the code 23 as the code 4. A rigid or a scalable set with a code that is not 4
    /// gives `false` if the manager globals byte +239 is clear or the code is not 16 thru 21 (`split_off_set`,
    /// 0x966c80). A uni- or a bi-scalable set gives `false` for each other code that is not 16 thru 18. The codes 16
    /// and 17 go to [`Self::set_split_off_one_point`], and 18 and 19 to [`Self::set_split_off_two_point`] (the angle
    /// flag is set for 17 and 19). A set with members goes to [`Self::rigid_set_resolve`] or to
    /// [`Self::scalable_set_resolve`].
    ///
    /// # Panics
    ///
    /// For a scalable set after the equal parameter pruner (bit 1 of +488), for the codes 20 (`split_off_line_set`,
    /// 0x962dc0) and 21 (`unsplit_translation_only`, 0x95f120), and where the split functions and the resolve of a set
    /// with members panic.
    pub(crate) fn set_resolve(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        let _ = unknown;
        let kind = self.app_set_data(g).kind;
        assert!(
            kind != SetKind::Scalable || self.g_nodes[g].flags & PRUNER_ACTED == 0,
            "the equal parameter pruner of DCM2_scalable_set_g_node::resolve (0x73bee0) comes with task C.1ev"
        );
        let code = self.set_resolvable(g);
        // The complete resolve: the code 4, and also the code 23 of a uni- or a bi-scalable set (0x2751a0).
        let complete = code == 4 || (kind.anisotropic() && code == 23);
        if !complete {
            // `DCM2_set_g_node::resolve` (0x966aa0) and the resolve of a scalable set (0x73bee0) give each code that
            // is not 4 to `split_off_set` (0x966c80). The resolve of a uni- or a bi-scalable set (0x2751a0) gives
            // only the codes 16 thru 18 to it, and 0 for each other code. `split_off_set` gives 0 if the manager
            // globals byte +239 (`DCM2_set_do_splitting`) is clear, or for a code that is not 16 thru 21.
            let limit = if kind.anisotropic() { 18 } else { 21 };
            if !self.globals.decompose_before_numeric || !(16..=limit).contains(&code) {
                return false;
            }
            return match code {
                16 | 17 => self.set_split_off_one_point(p, g, code == 17, unknown),
                18 | 19 => self.set_split_off_two_point(p, g, code == 19, unknown),
                20 => panic!(
                    "split_off_line_set (0x962dc0) of DCM2_set_g_node::resolve (0x966aa0) with the code 20 comes \
                     with task C.1ev"
                ),
                _ => panic!(
                    "unsplit_translation_only (0x95f120) of DCM2_set_g_node::resolve (0x966aa0) with the code 21 \
                     comes with task C.1ev"
                ),
            };
        }
        if !self.set_members(g).is_empty() {
            if kind == SetKind::Rigid {
                self.rigid_set_resolve(p, g, unknown);
            } else {
                self.scalable_set_resolve(p, g, unknown);
            }
            return true;
        }
        self.g_nodes[g].root_number = 0;
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[g].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.set_node_status(g, RESOLVED);
        self.resolve_internal(g);
        if kind.anisotropic() {
            self.geometry_mut(g).flags_372 &= !1;
        }
        true
    }

    /// Slot 185 of a set g node (`compute(args)`) of a set with no member. O(1).
    ///
    /// - A rigid set (0x963ca0): the root −1 gives the status 13. A set that is not `RESOLVED` gives `true` with no
    ///   change. Else `compute_set` (0x960080) finds no single bond and leaves the transform the identity, thus no
    ///   transform applies. `unacceptable_geometry_solution` (slot 76) of no member is `false`, and `restore_graph`
    ///   (slot 186, 0x95d000) writes the status 13.
    /// - A scalable set (0x737a20): with the incremental argument, `mark_incremental`. The root −1 gives the status 13.
    ///   Else `compute_set` (0x7378a0) gives `true` with no bond on the set and no active radius bond
    ///   (`compute_set_with_centre`, 0x7372e0). Then the status 13, `set_t_statuses(1)` (0x732050: the members, then
    ///   the set itself gets the worse t status), and `restore_graph`.
    /// - A uni- or a bi-scalable set (`DCM2_ani_scalable_set_g_node::compute`, 0x275f70): the same steps, with slot
    ///   226 (`regenerate_parametrics`, which acts on the members) before `compute_set` (0x275d00), and slot 378
    ///   (`scale_disallowed`) in place of slot 76. `compute_set` goes to slot 376 (`compute_set_with_centre`) when
    ///   the option 10210 is off or the set has no centre geometry. A uni-scalable set (0x73a090) with no bond on the
    ///   set and no active radius bond gives `true`. A bi-scalable set (0x2b9170) goes to
    ///   [`Self::compute_ani_scalable_set_numerically`]. A set whose scale is disallowed gives `false` with no status.
    ///
    /// # Panics
    ///
    /// For a scalable or a uni-scalable set with an active radius bond, for the option 10210 with a scaling centre
    /// geometry, for a set with members, and for the panics of [`Self::compute_ani_scalable_set_numerically`].
    pub(crate) fn set_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        let kind = self.app_set_data(g).kind;
        if !self.set_members(g).is_empty() {
            return if kind == SetKind::Rigid {
                self.rigid_set_compute(g, args)
            } else {
                self.scalable_set_compute(g, args)
            };
        }
        self.assert_set_has_no_members(g, "the compute of a set", 0x96_3ca0);
        if kind != SetKind::Rigid && args.incremental {
            self.mark_incremental(g);
        }
        if self.g_nodes[g].root_number == -1 {
            self.set_node_status(g, UNDER_DEF);
            return true;
        }
        if kind == SetKind::Rigid {
            if self.g_status(g) == RESOLVED {
                self.set_node_status(g, UNDER_DEF);
            }
            return true;
        }
        let centre =
            self.globals.options.flag(SCALING_CENTRE_OPTION) && !self.app_set_data(g).scaling_centre_geometry.is_null();
        assert!(
            !centre,
            "compute_set (0x7378a0, 0x275d00) of a scalable set with a scaling centre geometry comes with task C.1ez"
        );
        match kind {
            SetKind::Scalable => assert!(
                !self.has_active_radius_bond(g),
                "compute_set_with_centre (0x7372e0) of a scalable set with an active radius bond comes with task C.1ez"
            ),
            SetKind::UniScalable => {
                assert!(
                    !self.has_active_radius_bond(g),
                    "compute_set_with_centre (0x73a090) of a uni-scalable set with an active radius bond comes with \
                     task C.1ez"
                );
                if self.uni_scale_disallowed(g) {
                    return false;
                }
            }
            SetKind::BiScalable => {
                if !self.ani_scalable_compute_set(g, args) || self.bi_scale_disallowed(g) {
                    return false;
                }
            }
            SetKind::Rigid => unreachable!("a rigid set returns before the compute of a scalable set"),
        }
        self.set_node_status(g, UNDER_DEF);
        self.set_worst_t_status(g, TStatus::Resolution);
        true
    }

    /// `DCM2_ani_scalable_set_g_node::compute_ani_scalable_set_numerically(normal, propagate, centre_fixed)` (0x275b50):
    /// slot 376 of a bi-scalable set (`DCM2_bi_scalable_set_g_node::compute_set_with_centre`, 0x2b9170) and of a
    /// uni-scalable set with bonds on the set. `compute_set` (0x275d00, [`Self::ani_scalable_compute_set`]) gives
    /// `centre_fixed`. O(n + m) and the cost of the numeric solve.
    ///
    /// 1. A `DCM2_scalable_set_subdiagram(g, centre_fixed)` (0x955180): a subdiagram with the flag 1 (+176), the byte
    ///    +3672 (the scaling centre is fixed) `centre_fixed`, and the byte +3673 (too many constraints) 0.
    /// 2. `DCM2_scalable_set_subdiagram::compute_set` (0x955660): slot 12 (`collect_members`, 0x955e80), then
    ///    `process_members`, `estimate_size`, `set_minimized`, and `DCM2_subdiagram::compute(normal, propagate, true,
    ///    true)`. The compute results 2 and 3 give the code 2, the result 1 gives 1, and the result 0 gives 1 without
    ///    +3673, else 0.
    /// 3. The code 2: `get_transform` of the set, then `set_transforms_on_geometry` (0x275a90). That function walks
    ///    the members, then calls slot 226 (`regenerate_parametrics`, 0x95ccd0), which also walks the members. The
    ///    result is `true`.
    /// 4. The code 1: the set gets the identity transform (`set_transform_on_geometry(I, false)`, 0x591720), the
    ///    members get the identity with `set_transforms_on_geometry` (0x275a90), and the result is `false`. The code
    ///    0 changes nothing, and the result is `false`.
    ///
    /// Measured with `gdb` in the wide models 17773, 16998, 9143, 13845, and others: each compute of a fixed set with
    /// no member and no radius bond gives n = 0, m = 0, and the result 3.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::collect_scalable_set_members`] and of the numeric compute.
    pub(super) fn compute_ani_scalable_set_numerically(
        &mut self,
        g: Id<GNode>,
        args: &ComputeArgs,
        centre_fixed: bool,
    ) -> bool {
        let members = self.set_members(g);
        let mut s = Subdiagram::new(g, true).with_simplex(self.simplex());
        // The base constructor (0xabd7d0) sets the byte +156 of the global data.
        self.note_subdiagram();
        s.scalable_set = true;
        s.scaling_centre_fixed = centre_fixed;
        self.collect_scalable_set_members(&mut s);
        s.flag_357 = self.process_members(&mut s);
        self.estimate_size_in_view_mode(&mut s);
        s.minimum =
            s.v.iter()
                .any(|r| matches!(r.node, VNode::D(d) if self.is_a_minimum(d)));
        let p = self.subdiagram_partition(&s);
        let result = self.subdiagram_compute(
            p,
            &mut s,
            args.normal_pass,
            args.transform_propagation,
            true,
            true,
            None,
        );
        // `DCM2_scalable_set_subdiagram::compute_set` (0x955660): the results 2 and 3 give the code 2, 1 gives 1, and
        // 0 gives 1 without +3673 and 0 with it. The code 0 changes no transform.
        let code = match result {
            2 | 3 => 2,
            0 if s.too_many_constraints => 0,
            _ => 1,
        };
        if code == 0 {
            return false;
        }
        // The code 1: T is the identity (`set_identity`), `set_transform_on_geometry(T, false)` (0x591720) of the set
        // (`DCM2_geometry::set_transform`, 0x5b5ce0, for a type with no bit of 0xA703800), then the member walk below
        // with T, and the result `false`. The code 2: `get_transform` of the set, the member walk, and `true`. The
        // member walk is `set_transforms_on_geometry(T, false)` (0x275a90): each member that is not fixed (+140) and
        // is not a regenerated parametric gets `set_scale_transform_on_geometry`, then slot 226
        // (`regenerate_parametrics`).
        let t = if code == 1 {
            let identity = crate::model::transform::Transform2d::IDENTITY;
            if self.geometry(g).type_bit & 0xA70_3800 == 0 {
                self.geometry_set_transform(g, &identity);
            }
            identity
        } else {
            let view = self.bond_globals().view;
            self.geometry(g).slots.read(view.state, view.angular, view.epsilon)
        };
        for m in members {
            if self.g_nodes[m].fixed != FixedState::FIXED && !self.a_regenerated_parametric(m, false) {
                self.set_scale_transform_on_geometry(m, &t);
            }
        }
        self.set_regenerate_parametrics(g);
        code == 2
    }

    /// `DCM2_idimension_system::process_non_rigid_sets(list)` (0x63c990) on the unknown list (+56) of `p`, step 18 of
    /// `pre_process_constraints` (0x644050). O(n + m · b) in the nodes of the list and the members of the sets.
    ///
    /// With the option 10210, each node of the list from the head that is a non-rigid set (slot 888,
    /// `a_non_rigid_set`: a scalable, a uni-scalable, or a bi-scalable set) gets [`Self::deduce_scaling_centre`].
    /// The caller tests the counts of the non-rigid sets (global data +104, +108, and +112). The port does not keep
    /// these counts: a list with no non-rigid set gives no call, thus the test changes nothing.
    pub(crate) fn process_non_rigid_sets(&mut self, p: Id<Partition>) {
        if !self.globals.options.flag(SCALING_CENTRE_OPTION) {
            return;
        }
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.is_app_set(g) && self.app_set_data(g).kind != SetKind::Rigid {
                self.deduce_scaling_centre(g);
            }
        }
    }

    /// `DCM2_non_rigid_set::deduce_scaling_centre()` (0x734a70) of the set `set`. O(m · b) in the members and their
    /// bonds.
    ///
    /// A set with no member does not change. A system set (slot 440, `system(false)`: the internal scalable set of a
    /// spline, `process_spline_and_set_stack` 0x9a1ad0) first reads the first spline member (the type 5) from the head
    /// of the member list. With one, the centre (+680) of the set gets the centre (node data +56) of the spline, and the
    /// code (+688) of the set gets the code (node data +64) of the spline. If the spline is dragged directly
    /// (`being_dragged_directly(false)`), the function stops there.
    ///
    /// Then a set with the scaling centre code (+688) other than 1 does not change. Else the centre of
    /// [`Self::deduced_scaling_centre`], if one, goes into +680 ([`super::set_node::SetNodeData::deduced_centre`]),
    /// and into +56 of the spline data of a system set. A result `None` keeps the last value.
    ///
    /// Measured with `gdb` in the `matrix` session of the seed 4381: the internal scalable set of a spline has the
    /// code 1 and a null centre at the entry, and a point of its members at the exit.
    ///
    /// # Panics
    ///
    /// For a spline centre geometry of the application (the code 2): its g node is not in the port (task C.1jr).
    fn deduce_scaling_centre(&mut self, set: Id<GNode>) {
        if self.set_members(set).is_empty() {
            return;
        }
        let spline = if self.geometry_internal(set) {
            self.set_members(set)
                .into_iter()
                .find(|&m| self.geometry(m).kind == GeometryKind::SPLINE)
        } else {
            None
        };
        if let Some(sp) = spline {
            let data = self.spline(sp);
            assert!(
                data.scaling_centre_geometry.is_null(),
                "the centre geometry of the application of a spline in deduce_scaling_centre (0x734a70) comes with \
                 task C.1jr"
            );
            let (centre, code) = (data.deduced_centre, data.scaling_centre);
            let set_data = self.app_set_data_mut(set);
            set_data.deduced_centre = centre;
            set_data.scaling_centre = code;
            if self.being_dragged_directly(sp, false) {
                return;
            }
        }
        if self.app_set_data(set).scaling_centre != DEDUCED_CENTRE_CODE {
            return;
        }
        if let Some(centre) = self.deduced_scaling_centre(set) {
            self.app_set_data_mut(set).deduced_centre = Some(centre);
            if let Some(sp) = spline {
                self.spline_mut(sp).deduced_centre = Some(centre);
            }
        }
    }

    /// The centre that `DCM2_non_rigid_set::deduce_scaling_centre()` (0x734a70) writes into +680 of the set `set`
    /// with the scaling centre code 1 (+688). The result is `None` if the function writes nothing. O(m · b) in the
    /// members and their bonds.
    ///
    /// Only the points (the type 0) of the member list count, from the head. With L the linear resolution:
    ///
    /// 1. A point is "held" if it is fixed or frozen (+140 ≤ 1), dragged directly, or `fixed_frozen_dragged`
    ///    (0x731b00: a COINCIDENT of its bond list to a point that is fixed, frozen, or dragged directly). The points
    ///    with the most active bonds are counted, and the last one is kept. `bias` (0x731bc0) gives the bias of a
    ///    point (refer to [`Self::scaling_centre_bias`]): the first bias, or a bias not more than the best one and within
    ///    L of it, counts, and the last such point is kept.
    /// 2. One held point gives that point. Else, with no held point, one biased point gives that point. Else, with
    ///    neither, one point with the most bonds gives that point. Else one point gives that point.
    /// 3. Else the points, from the last one, get a score: 1 if held, 2 if the bias is within L of the last bias, and
    ///    4 with an active bond. The points whose score has the bit of the first class that exists (held 1, biased 2,
    ///    most bonds 4) stay. With no class, all the points stay.
    /// 4. From the last point that stays, the point with the smallest x of the position (slot 50 with `true`) wins.
    ///    Within L of x, the larger y wins.
    fn deduced_scaling_centre(&self, set: Id<GNode>) -> Option<Id<GNode>> {
        let linear = self.globals.resolutions.linear;
        let points: Vec<Id<GNode>> = self
            .set_members(set)
            .into_iter()
            .filter(|&m| self.geometry(m).kind.0 == 0)
            .collect();
        let held = |m: Id<GNode>| {
            matches!(self.g_nodes[m].fixed, FixedState::FIXED | FixedState::FROZEN)
                || self.being_dragged_directly(m, false)
                || self.fixed_frozen_dragged(m)
        };
        let (mut most, mut most_count, mut most_node) = (0_usize, 0, None);
        let (mut held_count, mut held_node) = (0, None);
        let (mut bias_count, mut best_bias, mut bias_node) = (0, 0.0, None);
        let mut last_bias = 0.0;
        for &m in &points {
            let n = self.active_bonds(m).len();
            if most < n {
                (most, most_count, most_node) = (n, 1, Some(m));
            } else if most > 0 && most == n {
                most_count += 1;
                most_node = Some(m);
            }
            if held(m) {
                held_count += 1;
                held_node = Some(m);
            }
            if let Some(b) = self.scaling_centre_bias(m) {
                last_bias = b;
                if bias_count != 0 && b <= best_bias {
                    if linear > (b - best_bias).abs() {
                        bias_count += 1;
                        bias_node = Some(m);
                    }
                } else {
                    (bias_count, best_bias, bias_node) = (1, b, Some(m));
                }
            }
        }
        if held_count == 1 {
            return held_node;
        }
        if held_count == 0 && bias_count == 1 {
            return bias_node;
        }
        if held_count == 0 && bias_count == 0 && most_count == 1 {
            return most_node;
        }
        if points.len() == 1 {
            return points.first().copied();
        }
        let mask = if held_count != 0 {
            1
        } else if bias_count != 0 {
            2
        } else if most_count != 0 {
            4
        } else {
            0
        };
        let stay: Vec<Id<GNode>> = points
            .iter()
            .rev()
            .copied()
            .filter(|&m| {
                if mask == 0 {
                    return true;
                }
                let mut score = i32::from(held(m));
                if self
                    .scaling_centre_bias(m)
                    .is_some_and(|b| linear > (b - last_bias).abs())
                {
                    score += 2;
                }
                if !self.active_bonds(m).is_empty() {
                    score += 4;
                }
                score & mask != 0
            })
            .collect();
        let view = self.bond_globals().view;
        let position = |m: Id<GNode>| self.bond_geometry(m).value(&view);
        let mut winner = *stay.first()?;
        for &m in &stay[1..] {
            let (p, q) = (position(winner), position(m));
            if p.x <= q.x + linear {
                if linear >= (p.x - q.x).abs() && q.y > p.y {
                    winner = m;
                }
            } else {
                winner = m;
            }
        }
        Some(winner)
    }

    /// `fixed_frozen_dragged(g)` (0x731b00): a bond of the list of `g` (+168, all its bonds) whose partner is a
    /// point, whose d node is a COINCIDENT that is not a dimension, and whose partner is fixed, frozen, or dragged
    /// directly. O(b).
    fn fixed_frozen_dragged(&self, g: Id<GNode>) -> bool {
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| {
                let partner = self.other_node(h);
                let d = &self.d_nodes[self.bonds[h].d_node];
                self.geometry(partner).kind.0 == 0
                    && !crate::numeric::cache::a_dimension(d.kind)
                    && d.kind.0 == 6
                    && (matches!(self.g_nodes[partner].fixed, FixedState::FIXED | FixedState::FROZEN)
                        || self.being_dragged_directly(partner, false))
            })
    }

    /// `bias(g, &w)` (0x731bc0): the weight of the resolving bias of the kind 2 of `g` (`resolving_bias`), or the
    /// largest weight of the kind 2 of the points that are COINCIDENT to `g` (each bond of the list +168, with a d node
    /// that is not a dimension). The first weight comes first. `None` if no node has the kind 2. O(b).
    fn scaling_centre_bias(&self, g: Id<GNode>) -> Option<f64> {
        let weight = |n: Id<GNode>| match self.g_nodes[n].active_bias {
            Some((2, w)) => Some(w),
            _ => None,
        };
        let mut best = weight(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let partner = self.other_node(h);
            let d = &self.d_nodes[self.bonds[h].d_node];
            if self.geometry(partner).kind.0 != 0 || crate::numeric::cache::a_dimension(d.kind) || d.kind.0 != 6 {
                continue;
            }
            if let Some(w) = weight(partner) {
                best = Some(match best {
                    Some(b) if crate::branch::jbe(w, b) => b,
                    _ => w,
                });
            }
        }
        best
    }

    /// `DCM2_scalable_set_subdiagram::collect_members` (slot 12, 0x955e80). O(m · b) in the members and their bonds.
    ///
    /// 1. The set gets the flag. The r node of each active radius bond (+52 is 0) of the set, in the order of the list
    ///    (+176), goes onto the v stack.
    /// 2. Each member, from the head: a fixed or frozen member (+140 is 0 or 1) goes onto the fixed stack. Each other
    ///    member walks its active bonds: each d node with no flag gets the flag. A d node that is not invalid in the
    ///    set (slot 266, [`Self::invalid_within_scalable_set`]), or that is on a curve length, goes onto the v stack.
    ///    Then the partner of the bond, if it is not in the set and has no flag, goes onto the fixed stack and gets
    ///    the flag.
    /// 3. The r node of each of the first (active count) radius bonds of each member, from the head, goes onto the v
    ///    stack.
    /// 4. The set goes onto the member stack. `initialise_arrays` copies each stack from its top: each array has the
    ///    reverse order of its pushes.
    ///
    /// # Panics
    ///
    /// For a partner that is a pattern star (the type 15, `add_star_node`).
    pub(super) fn collect_scalable_set_members(&self, s: &mut Subdiagram) {
        let g = s.seed;
        let mut v: Vec<VNode> = self.g_nodes[g].radius_bonds.map_or_else(Vec::new, |list| {
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .filter(|&h| !self.radius_bonds[h].passive)
                .map(|h| VNode::R(self.radius_bonds[h].r_node))
                .collect()
        });
        let mut fixed = Vec::new();
        let mut flagged_d = std::collections::HashSet::new();
        let mut flagged_g = std::collections::HashSet::from([g]);
        let members = self.set_members(g);
        for &m in &members {
            if self.g_nodes[m].fixed.0 <= 1 {
                fixed.push(m);
                continue;
            }
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if !flagged_d.insert(d) {
                    continue;
                }
                if self.invalid_within_scalable_set(d) && !self.on_curve_length(d) {
                    continue;
                }
                v.push(VNode::D(d));
                let partner = self.other_node(h);
                if self.my_set(partner) != Some(g) && flagged_g.insert(partner) {
                    assert!(
                        self.geometry(partner).kind.0 != 15,
                        "add_star_node of DCM2_scalable_set_subdiagram::collect_members (0x955e80) comes with task \
                         C.1jl"
                    );
                    fixed.push(partner);
                }
            }
        }
        for &m in &members {
            if let Some(list) = self.g_nodes[m].radius_bonds {
                let n = usize::try_from(self.g_nodes[m].radius_bond_counts.0[0]).unwrap_or(0);
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                    .into_iter()
                    .take(n)
                {
                    v.push(VNode::R(self.radius_bonds[h].r_node));
                }
            }
        }
        s.g = vec![NumericG::new(g)];
        s.fixed = fixed.iter().rev().map(|&x| NumericG::new(x)).collect();
        s.v = v.iter().rev().map(|&x| NumericV::new(x)).collect();
    }

    /// `DCM2_bi_scalable_set_g_node::scale_disallowed` (slot 378, 0x2b9180). O(1).
    ///
    /// λ1 and λ2 are the two scale factors of the set geometry ([`TransformSlots::scale_transform1`] and
    /// [`TransformSlots::scale_transform2`] with the angular resolution), and the limit is `min_scaling` (0x967240):
    /// 100 times the angular resolution. The result is `true` if λ1 is less than 0 without the option 10370, if λ2 is
    /// less than 0 without the option 10380, or if the limit is more than |λ1| or more than |λ2|. Each compare is a
    /// `comisd` with `ja`, thus a NaN gives `false`.
    ///
    /// [`TransformSlots::scale_transform1`]: crate::model::view::TransformSlots::scale_transform1
    /// [`TransformSlots::scale_transform2`]: crate::model::view::TransformSlots::scale_transform2
    pub(super) fn bi_scale_disallowed(&self, g: Id<GNode>) -> bool {
        let angular = self.globals.resolutions.angular;
        let slots = &self.geometry(g).slots;
        let lambda1 = slots.scale_transform1(self.globals.apply_state, angular);
        let lambda2 = slots.scale_transform2(self.globals.apply_state, angular);
        let limit = angular * 100.0;
        (!self.globals.options.flag(NEGATIVE_BI_SCALE_1_OPTION) && 0.0 > lambda1)
            || (!self.globals.options.flag(NEGATIVE_BI_SCALE_2_OPTION) && 0.0 > lambda2)
            || limit > lambda1.abs()
            || limit > lambda2.abs()
    }

    /// `true` if the list of the radius bonds of `g` (+176) has a bond that is not passive (+52 is 0). O(b).
    pub(crate) fn has_active_radius_bond(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].radius_bonds.is_some_and(|list| {
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .any(|h| !self.radius_bonds[h].passive)
        })
    }

    /// `DCM2_uni_scalable_set_g_node::scale_disallowed` (slot 378, 0x731870). O(1).
    ///
    /// λ is the first scale factor of the set geometry ([`TransformSlots::scale_transform1`] with the angular
    /// resolution), and the limit is `min_scaling` (0x967240): 100 times the angular resolution. With the option
    /// 10350, the result is `limit > |λ|`. Without it, a λ that is not 0 or more (also a NaN) gives `true`.
    ///
    /// [`TransformSlots::scale_transform1`]: crate::model::view::TransformSlots::scale_transform1
    pub(super) fn uni_scale_disallowed(&self, g: Id<GNode>) -> bool {
        let angular = self.globals.resolutions.angular;
        let lambda = self
            .geometry(g)
            .slots
            .scale_transform1(self.globals.apply_state, angular);
        let limit = angular * 100.0;
        if self.globals.options.flag(NEGATIVE_UNI_SCALE_OPTION) || lambda >= 0.0 {
            return limit > lambda.abs();
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, GType};

    use super::SCALING_CENTRE_OPTION;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// The pre-process deduction keeps its centre: a point that goes into the set after it does not change the centre,
    /// an empty set gets no centre, and the clean up of the set clears the centre.
    #[test]
    fn the_deduced_centre_comes_from_the_pre_process_and_goes_with_the_clean_up() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::ScalableSet));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.shapes.insert(4, Shape::Point([-1.0, 0.0]));
        app.shapes.insert(5, Shape::Set(GType::ScalableSet));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        assert!(s.globals.options.flag(SCALING_CENTRE_OPTION));
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let p = [2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let empty = s.add_g(AppPtr::from_addr(5)).expect("a set");
        s.add_d(AppPtr::from_addr(10), p[0], p[1]).expect("a dimension");
        s.add_to_set(p[0], set);
        s.add_to_set(p[1], set);
        let main = s.main;
        s.process_non_rigid_sets(main);
        // The two points have one bond each, thus the point with the smallest x is the centre.
        assert_eq!(s.app_set_data(set).deduced_centre, Some(p[1]));
        assert_eq!(s.app_set_data(empty).deduced_centre, None);
        // The point 4 has a smaller x, but it comes after the pre-process.
        s.add_to_set(p[2], set);
        assert_eq!(s.app_set_data(set).deduced_centre, Some(p[1]));
        s.app_set_data_mut(set).scaling_centre = 0;
        s.clean_up_set(set);
        assert_eq!(s.app_set_data(set).deduced_centre, None);
        assert_eq!(s.app_set_data(set).scaling_centre, 1);
    }

    /// A system set with no spline member deduces its centre as a set of the application does.
    #[test]
    fn a_system_scalable_set_with_no_spline_deduces_its_centre_from_its_points() {
        let mut app = TestApp::default();
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = [2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.add_d(AppPtr::from_addr(10), p[0], p[1]).expect("a dimension");
        let main = s.main;
        let unknown = s.partitions[main].unknown;
        let set = s.new_internal_set_of(unknown, crate::system::set_node::SetKind::Scalable);
        s.add_to_set(p[0], set);
        s.add_to_set(p[1], set);
        assert!(s.geometry_internal(set));
        s.process_non_rigid_sets(main);
        assert_eq!(s.app_set_data(set).deduced_centre, Some(p[1]));
    }
}
