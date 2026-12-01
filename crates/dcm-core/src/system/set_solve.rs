//! The resolve and the compute of a set g node with no member (task C.1ev): slot 165 (`resolvable`), slot 178
//! (`mark_resolved`), slot 174 (`resolve`), and slot 185 (`compute`) of `DCM2_set_g_node`, `DCM2_scalable_set_g_node`,
//! and `DCM2_ani_scalable_set_g_node`.
//!
//! The functions of the original walk the member list (slot 26) at each step: the depths, the statuses, the passive
//! bonds, the supports, and the transforms of the members. A set with members stops by name, because the set solvers
//! of the members (`split_off_set`, `compute_set`, and the scaling bonds) have no port here.

use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::set_node::SetKind;
use super::{Partition, System};
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::TStatus;
use crate::resolve::s_index::SIndexCase;

/// The option 10210: `compute_set` of a scalable set fixes its scaling centre geometry for the compute.
const SCALING_CENTRE_OPTION: i32 = 10210;
/// The option 10350: `scale_disallowed` of a uni-scalable set lets a negative scale through.
const NEGATIVE_UNI_SCALE_OPTION: i32 = 10350;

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
    /// scalable set (0x276190) do not.
    ///
    /// # Panics
    ///
    /// For a set with members.
    pub(crate) fn set_resolvable(&mut self, g: Id<GNode>) -> i32 {
        if self.g_status(g) == 2 {
            return 0;
        }
        self.assert_set_has_no_members(g, "the resolvable test of a set", 0x95_f4e0);
        if self.app_set_data(g).kind == SetKind::Rigid {
            self.set_s_index_case(g, SIndexCase::LARGE);
        }
        4
    }

    /// Slot 178 of a set g node (`mark_resolved(alt, want, prune)`): the level. O(1).
    ///
    /// - A rigid set (0x95bf60): the code of slot 165 goes into +288, and the level is 1 for a code that is not 0.
    /// - A scalable set (0x731dd0): bit 1 of +488 goes, the code goes into +288, and a code that is not 0 writes the
    ///   case 4 into the s index and gives 1. The code 0 with `prune` looks for a spline member for the equal parameter
    ///   pruner: a set with no member gives 0.
    /// - A uni- or a bi-scalable set (0x275150): the code goes into +288. The code 23 gives 2, and each other code that
    ///   is not 0 writes the case 4 into the s index and gives 1.
    pub(crate) fn set_mark_resolved(&mut self, g: Id<GNode>) -> i32 {
        let kind = self.app_set_data(g).kind;
        if kind == SetKind::Scalable {
            self.g_nodes[g].flags &= !PRUNER_ACTED;
        }
        let code = self.set_resolvable(g);
        self.g_nodes[g].resolvable_type = code;
        if code == 0 {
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
    /// The code 0 of a uni- or a bi-scalable set gives `false` with no change.
    ///
    /// # Panics
    ///
    /// For a scalable set after the equal parameter pruner (bit 1 of +488), for each other code that is not 4
    /// (`split_off_set`, 0x966c80), and for a set with members.
    pub(crate) fn set_resolve(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        let _ = unknown;
        let kind = self.app_set_data(g).kind;
        assert!(
            kind != SetKind::Scalable || self.g_nodes[g].flags & PRUNER_ACTED == 0,
            "the equal parameter pruner of DCM2_scalable_set_g_node::resolve (0x73bee0) comes with task C.1ev"
        );
        let code = self.set_resolvable(g);
        if code == 0 && kind.anisotropic() {
            return false;
        }
        assert!(
            code == 4,
            "DCM2_set_g_node::split_off_set (0x966c80) with the code {code} comes with task C.1ev"
        );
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
    ///   set and no active radius bond gives `true`. A set whose scale is disallowed gives `false` with no status.
    ///
    /// # Panics
    ///
    /// For a bi-scalable set (`compute_ani_scalable_set_numerically`, 0x275b50), for a scalable or a uni-scalable set
    /// with an active radius bond, for the option 10210 with a scaling centre geometry, and for a set with members.
    pub(crate) fn set_compute(&mut self, g: Id<GNode>, args: &ComputeArgs) -> bool {
        let kind = self.app_set_data(g).kind;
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
            _ => panic!(
                "DCM2_ani_scalable_set_g_node::compute_ani_scalable_set_numerically (0x275b50) of a bi-scalable set \
                 comes with task C.1ez"
            ),
        }
        self.set_node_status(g, UNDER_DEF);
        self.set_worst_t_status(g, TStatus::Resolution);
        true
    }

    /// `true` if the list of the radius bonds of `g` (+176) has a bond that is not passive (+52 is 0). O(b).
    fn has_active_radius_bond(&self, g: Id<GNode>) -> bool {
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
    fn uni_scale_disallowed(&self, g: Id<GNode>) -> bool {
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
