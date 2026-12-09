//! The compute of a uni- or a bi-scalable set with its scaling centre fixed: `DCM2_ani_scalable_set_g_node::
//! compute_set` (0x275d00) and the temporary `DCM2_fixed_set` (the constructor 0xabb260, `initialise` 0xacbad0, and
//! the destructor 0xabb280).
//!
//! With the option 10210 and a centre g node that is not fixed, not frozen, and not dragged directly, the original
//! fixes the centre for one compute: the centre gets the fixed state 0, and if it is then the only fixed member of the
//! set (+576), a `DCM2_fixed_set` puts a fixed internal point at the position of the centre, frees the centre, and
//! joins the two with a COINCIDENT. The bond of that COINCIDENT on the side of the point is passive. Thus the
//! subdiagram of the set (`collect_members`, 0x955e80) gets the COINCIDENT from the centre, and the point as a fixed
//! node. The compute runs with the byte +3672 (`scaling_centre_fixed`) set. After it, the destructor erases the
//! COINCIDENT and the point, and the centre gets its state again. A failed compute runs again without the centre.
//!
//! Measured with `gdb` in the api model 3: each compute of the bi-scalable set gives the fixed set of the member 14
//! (a point), and the new point gets the identity class (+144) and the concentric class (+152) of the member.

use dcm_frustum::app::Application;

use super::nodes::{DNode, FixedState, GNode};
use super::set_solve::SCALING_CENTRE_OPTION;
use super::{Partition, System};
use crate::compute::ComputeArgs;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;

/// The reason 4 of `DCM2_g_node::set_fixed_state` (0x5e6110): only the state changes.
const REASON_STATE_ONLY: u32 = 4;
/// The reason 0 of `DCM2_g_node::set_fixed_state`: `now_fixed` for the state 0.
const REASON_NOW_FIXED: u32 = 0;

/// A `DCM2_fixed_set` (40 bytes): the set (+0), its fixed member (+8), the new fixed point (+16), and the COINCIDENT
/// of the two (+24). The d node +32 of a line member is not in the port (refer to [`System::fixed_set_initialise`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FixedSet {
    /// The fixed member of the set (+8, `fixed_gn`)
    pub fixed: Id<GNode>,
    /// The new internal point (+16), fixed at the position of the member
    pub point: Id<GNode>,
    /// The COINCIDENT of the point and the member (+24), in the system dimension list
    pub coincident: Id<DNode>,
}

impl<F: Application> System<F> {
    /// `DCM2_non_rigid_set::centre_gnode()` (0x732ca0): the centre g node of the application (+672), else the deduced
    /// centre (+680) that `deduce_scaling_centre` wrote in the last pre-process (refer to
    /// [`super::set_node::SetNodeData::deduced_centre`]). O(1).
    ///
    /// Measured with `gdb` in the `wide` model of the seed 911: the translation drag of an empty bi-scalable set
    /// makes the internal point of the drag after the pre-process, thus +680 stays null and the compute of the set
    /// does not fix the point.
    ///
    /// # Panics
    ///
    /// For a centre geometry of the application (the code 2): the g node of the pointer +672 is not in the port.
    pub(super) fn centre_g_node(&self, set: Id<GNode>) -> Option<Id<GNode>> {
        let data = self.app_set_data(set);
        assert!(
            data.scaling_centre_geometry.is_null(),
            "the centre geometry of the application (+672) of DCM2_non_rigid_set::centre_gnode (0x732ca0) comes with \
             task C.1jr"
        );
        data.deduced_centre
    }

    /// `DCM2_ani_scalable_set_g_node::compute_set(normal, propagate)` (0x275d00) of a uni- or a bi-scalable set. The
    /// result is the result of slot 376 (`compute_set_with_centre`, [`Self::scalable_compute_set_with_centre`]). O(m ·
    /// b) and the cost of the computes.
    ///
    /// 1. Without the option 10210, with no centre g node, or with a centre that is fixed or frozen (+140 is 0 or 1)
    ///    or dragged directly: slot 376 with `centre_fixed` false.
    /// 2. Else the centre gets the state 0 (reason 4), then `update_contains_fixed` (0x95f050) and slot 92
    ///    (`update_unmovable_status`) of the set ([`Self::set_initialise_after_constraints`]).
    /// 3. With one fixed member (+576): [`Self::fixed_set_initialise`], then `passify` of each bond of the centre whose
    ///    partner bond (+64) has the new point as its graph node. Then slot 376 with `centre_fixed` true, and the
    ///    destructor ([`Self::fixed_set_erase`]).
    /// 4. The centre gets its state again (reason 4), then `update_contains_fixed` and slot 92 again.
    /// 5. A result `true` of the step 3 is the result. Else slot 376 with `centre_fixed` false.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::centre_g_node`], [`Self::fixed_set_initialise`], and slot 376.
    pub(super) fn ani_scalable_compute_set(&mut self, set: Id<GNode>, args: &ComputeArgs) -> bool {
        let centre = if self.globals.options.flag(SCALING_CENTRE_OPTION) {
            self.centre_g_node(set)
        } else {
            None
        };
        let Some(centre) = centre else {
            return self.scalable_compute_set_with_centre(set, args, false);
        };
        let state = self.g_nodes[centre].fixed;
        if matches!(state, FixedState::FIXED | FixedState::FROZEN) || self.being_dragged_directly(centre, false) {
            return self.scalable_compute_set_with_centre(set, args, false);
        }
        self.set_fixed_state(centre, FixedState::FIXED, REASON_STATE_ONLY);
        self.set_initialise_after_constraints(set);
        let solved = match self.app_set_data(set).fixed_member {
            Some(fixed) => {
                let p = self.partition_of(set);
                let fixed_set = self.fixed_set_initialise(p, fixed);
                self.passify_bonds_to(centre, fixed_set.point);
                let solved = self.scalable_compute_set_with_centre(set, args, true);
                self.fixed_set_erase(fixed_set);
                solved
            }
            None => false,
        };
        self.set_fixed_state(centre, state, REASON_STATE_ONLY);
        self.set_initialise_after_constraints(set);
        solved || self.scalable_compute_set_with_centre(set, args, false)
    }

    /// The passify loop of `compute_set` (0x275d00, decompiled lines 70 thru 89): each bond of the list of `centre`
    /// (+168, the active and the passive bonds, from the head) whose partner bond (+64) has `point` as its graph node
    /// (`DCM2_h_node::graph_node`) gets `DCM2_h_node::passify` (0x61db80) of that partner bond. O(b).
    fn passify_bonds_to(&mut self, centre: Id<GNode>, point: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[centre].bonds) {
            let partner = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            if self.graph_node(self.bonds[partner].g_node) == point {
                self.passify_bond(partner);
            }
        }
    }

    /// `DCM2_fixed_set::initialise(set)` (0xacbad0) with the fixed member `fixed` (+576) of the set in the partition
    /// `p`. O(n) in the g nodes of the unknown list, plus the type classes.
    ///
    /// 1. A `DCM2_point` at slot 50 (`value(true)`) of the geometry of `fixed`, and a g node for it at the head of the
    ///    unknown list (+56) of `p`, with `DCM2_g_node::initialise` ([`Self::new_initialised_point`]).
    /// 2. The identity class (+144) becomes 0, `reset_equivalence_classes` (0x5e82e0), and
    ///    `remove_from_type_classes` (0x27e2b0, `delete_type_nodes`).
    /// 3. The point gets the fixed state 0, and `fixed` gets the state 2 (the reason 4 for the two).
    /// 4. `make_constraint(point, IDENTICAL, fixed, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) with the
    ///    system dimension list D (+144): a COINCIDENT ([`Self::make_identical`]).
    /// 5. The identity class of the point becomes the identity class of `fixed`.
    ///
    /// # Panics
    ///
    /// For a member that is not a point: the line of the original (`DCM2_line` from slots 51 and 52, the parallel
    /// class +148, and the d node of the type 4 at +32) comes with task C.1jr, and each other type has no geometry
    /// in the original.
    pub(crate) fn fixed_set_initialise(&mut self, p: Id<Partition>, fixed: Id<GNode>) -> FixedSet {
        assert!(
            self.geometry(fixed).kind == GeometryKind::POINT,
            "DCM2_fixed_set::initialise (0xacbad0) of a member of the type {} comes with task C.1jr",
            self.geometry(fixed).kind.0
        );
        let view = self.bond_globals().view;
        let position = self.bond_geometry(fixed).value(&view);
        let unknown = self.partitions[p].unknown;
        let point = self.new_initialised_point(position, unknown);
        self.g_nodes[point].identity_class = 0;
        self.reset_equivalence_classes(&[point]);
        self.delete_type_nodes(point);
        self.set_fixed_state(point, FixedState::FIXED, REASON_STATE_ONLY);
        self.set_fixed_state(fixed, FixedState::FREE, REASON_STATE_ONLY);
        let list = self.partitions[p].system_dimensions;
        let coincident = self.make_identical(p, point, fixed, list);
        self.g_nodes[point].identity_class = self.g_nodes[fixed].identity_class;
        FixedSet {
            fixed,
            point,
            coincident,
        }
    }

    /// `DCM2_fixed_set::~DCM2_fixed_set()` (0xabb280). O(b) in the bond items of the type classes.
    ///
    /// 1. Slot 21 (`erase`) of the COINCIDENT (+24): the bond items of its two bonds go (the second bond first), then
    ///    the d node ([`Self::erase_d_node`]). A d node of the system dimension list sends no callback.
    /// 2. The fixed member (+8) gets the fixed state 0 with the reason 0.
    /// 3. Slot 21 of the point (+16): its type nodes go, then the g node ([`Self::erase_g_node`]). An internal point
    ///    sends no callback.
    pub(crate) fn fixed_set_erase(&mut self, fixed_set: FixedSet) {
        let [first, second] = self.d_nodes[fixed_set.coincident].bonds;
        for h in [second, first] {
            self.erase_bond_items(h);
        }
        self.erase_d_node(fixed_set.coincident);
        self.set_fixed_state(fixed_set.fixed, FixedState::FIXED, REASON_NOW_FIXED);
        self.delete_type_nodes(fixed_set.point);
        self.erase_g_node(fixed_set.point);
    }

    /// `DCM2_g_node::delete_type_nodes()` (`remove_from_type_classes`, 0x27e2b0): each type node of `g` goes, and the
    /// node leaves the member list of its type class. O(t) in the type nodes.
    fn delete_type_nodes(&mut self, g: Id<GNode>) {
        let classes = &mut self.type_classes;
        classes.type_nodes.retain(|&(node, _, _), &mut class| {
            if node == g
                && let Some(c) = classes.classes.get_mut(class)
            {
                c.members.retain(|&m| m != g);
            }
            node != g
        });
    }
}
