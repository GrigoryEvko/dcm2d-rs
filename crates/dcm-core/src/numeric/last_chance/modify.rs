//! `DCM2_last_chance_subdiag::lc_modify_transforms()` (0x679c70, slot 6 of the subdiagram) and
//! `DCM2_geometry::reset_transform_to_start` (0x5b5500).
//!
//! `DCM2_subdiagram::compute` (0x762f50) calls slot 6 after the state caches and the size cache. The base function
//! (0x687be0) does nothing. The function of the last chance puts the members back to their start position, and
//! jiggles the members with the flag `fl_jig`.
//!
//! Measured with `gdb` in `x2_comsol_polygon` (step 633, the four calls of the four `execute`): the drag mode +26056
//! is 0, and the 22 members of the stack +24944 are 20 points and lines and two equal sizes (the type bit 0x800).
//! Each point and line has bit 0 of the geometry +372 set and no flag +19608. Thus no member gets `fl_jig`, and
//! `apply_move_transforms` does not occur. Slot 125 and slot 228 of the root (a resolved set) give null.
//! `jiggled_geometries_compute` gives 1, 0, 1, and 1, and `jiggle_resolved_list(1.0, fl_jig)` follows the result 1.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::LastChance;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

/// The type bits that are not a geometry (0xA703800)
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;
/// The drag mode 2 of a last chance (+26056): the drag of the minimum distance (`is_last_chance_with_created_min_dist`)
const CREATED_MIN_DIST: i32 = 2;

/// The data of a `DCM2_last_chance_subdiag` that `lc_modify_transforms` reads. `DCM2_subdiagram::compute` gets only
/// the subdiagram part of the object, thus the last chance gives this copy to it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LcModify {
    /// The root (+3680)
    pub root: Id<GNode>,
    /// The stack of the members (+24944). The last item is the top.
    pub members: Vec<Id<GNode>>,
    /// The drag mode (+26056)
    pub drag_mode: i32,
    /// The nodes with the flag +19600 (its bits are at +19608): `compute` (0x678490) gives it to the two ends of a
    /// d node of the type 7 whose circle root changes ([`LastChance::circle_roots`]).
    pub circle_roots: Vec<Id<GNode>>,
}

impl LcModify {
    /// The data of `lc` for `lc_modify_transforms`. O(n) in the members.
    #[must_use]
    pub fn of(lc: &LastChance) -> Self {
        Self {
            root: lc.root,
            members: lc.member_stack.clone(),
            drag_mode: lc.drag_mode,
            circle_roots: lc.circle_roots.clone(),
        }
    }
}

/// `DCM2_flagged_nodes_base::push` (0x500660): a node that has the flag of the object does not go onto the stack
/// again. The last item is the top. O(n) in the stack.
fn push_flagged(stack: &mut Vec<Id<GNode>>, g: Id<GNode>) {
    if !stack.contains(&g) {
        stack.push(g);
    }
}

impl<F: Application> System<F> {
    /// `DCM2_last_chance_subdiag::lc_modify_transforms()` (0x679c70). O(n) in the members, and the cost of the jiggle.
    ///
    /// The auto-reset flag `fl_jig` and a `DCM2_flagged_nodes` stack (with its own flag) start empty.
    ///
    /// 1. With a drag mode other than 2: for each member from the top whose geometry has none of the type bits
    ///    0xA703800, and that has bit 0 of the geometry +372 clear (`DCM2_geometry::flag(0)`, 0x5c8b90) or the flag
    ///    +19608: the member gets `fl_jig`. A member that `lc_being_dragged` gives goes to its start transform
    ///    ([`Self::reset_transform_to_start`]). Each other member gets geometry slot 27 (`reset_transform(false)`).
    ///    Then the member goes onto the stack.
    /// 2. With the drag mode 2: each member from the top whose geometry has none of the type bits gets slot 27 with
    ///    `true`, then `fl_jig`, and goes onto the stack.
    /// 3. With a stack that is not empty (LABEL_44): a second stack gets slot 62 (`original`) of each node from the
    ///    bottom (the first push), then the node. `apply_move_transforms` of the system of the last node of that loop
    ///    (the top of the stack) gets the second stack ([`Self::lc_apply_move_transforms`]).
    /// 4. The g records of slot 125 of the root (`get_subdiagram`: the subdiagram of a numerical g node, null for
    ///    each other class) get `fl_jig`.
    /// 5. With `jiggled_geometries_compute`: `jiggle_resolved_list(1.0, fl_jig)` of the system of the root.
    ///
    /// Slot 26 (`glist`, 0x5f0fd0) gives null for each node class of the port: only a `DCM2_set_g_node` has a list,
    /// and the port makes no such node. Thus the members of the lists of the members (in the steps 1 and 2) and the
    /// last loop of the original, which moves the lines of the lists of the members onto their parents
    /// (`then_translate`), do not occur. Slot 228 of the root (`set_gnode`, 0x2834d0) gives null for the same
    /// reason, thus the set step (decompiled lines 257 thru 300) does not occur.
    ///
    /// # Panics
    ///
    /// Where `apply_move_transforms`, `lc_being_dragged`, slot 27, and the jiggle panic.
    pub(crate) fn lc_modify_transforms(&mut self, lc: &LcModify) {
        let mut jig = BTreeSet::new();
        let mut stack = Vec::new();
        let geometry = |s: &Self, g: Id<GNode>| s.geometry(g).type_bit & NOT_GEOMETRY_BITS == 0;
        for &g in lc.members.iter().rev() {
            if !geometry(self, g) {
                continue;
            }
            if lc.drag_mode == CREATED_MIN_DIST {
                self.reset_transform(g, true);
                jig.insert(g);
                push_flagged(&mut stack, g);
                continue;
            }
            let held = self.geometry(g).flags_372 & 1 != 0;
            if held && !lc.circle_roots.contains(&g) {
                continue;
            }
            jig.insert(g);
            if self.lc_being_dragged(g) {
                self.reset_transform_to_start(g);
            } else {
                self.reset_transform(g, false);
            }
            push_flagged(&mut stack, g);
        }
        if let Some(&last) = stack.last() {
            let mut moved = Vec::new();
            for &g in &stack {
                push_flagged(&mut moved, self.split_original(g));
                push_flagged(&mut moved, g);
            }
            let p = self.partition_of(last);
            self.lc_apply_move_transforms(p, &moved);
        }
        if let Some(sub) = self.g_nodes[lc.root].subdiagram.as_deref() {
            jig.extend(sub.g.iter().map(|r| r.node));
        }
        if self.jiggled_geometries_compute() {
            let p = self.partition_of(lc.root);
            self.jiggle_resolved_list_flagged(p, 1.0, Some(&jig));
        }
    }

    /// `DCM2_idimension_system::apply_move_transforms(flagged)` (0x701400) for the nodes of `lc_modify_transforms`.
    /// The result is `true` if the function acts. O(1) without the last command 4 or 7.
    ///
    /// The function acts only if the last command of the system (+2800) is 4 or 7 (a move and evaluate). Else it does
    /// nothing and gives `false`: no flagged node, no transform, and no write of the byte +2537. With the last command
    /// 4 or 7, it reads the move transforms of the system (+2664) for the nodes that have the flag of `flagged`
    /// (`set_move_transform`, the parametric dependants, the clones, and the patterns), then the splines and the
    /// conics, the dynamic roots of three d node lists, and it sets the byte +2537.
    ///
    /// # Panics
    ///
    /// For the last command 4 or 7: the move transforms of a move and evaluate come with task K.5.
    pub(super) fn lc_apply_move_transforms(&mut self, p: Id<crate::system::Partition>, moved: &[Id<GNode>]) -> bool {
        let _ = moved;
        if !matches!(self.partitions[p].last_command, 4 | 7) {
            return false;
        }
        super::not_ported(
            "DCM2_idimension_system::apply_move_transforms of lc_modify_transforms with the last command 4 or 7",
            0x70_1400,
            "K.5",
        )
    }

    /// `DCM2_geometry::reset_transform_to_start()` (0x5b5500): the slot S(state) of the geometry of `g` becomes the
    /// identity. O(1).
    ///
    /// The original first asks the byte +33 of the manager globals and the geometry +384. With the two, slot 6 of the
    /// object at +384 (`(0, 1)`) is the result. The geometry +384 is the object of `cache_geometry_position` (notes
    /// section 110), and the port makes no such object. Interpretation, not measured: the manager globals +352 is 0
    /// (notes section 95.4), thus no geometry gets the object.
    ///
    /// # Panics
    ///
    /// For the types 8 and 9, whose directed identity (`set_directed_identity` with slot 77 or 78) comes with task
    /// B.5.
    pub(crate) fn reset_transform_to_start(&mut self, g: Id<GNode>) {
        let v = self.globals.apply_state.slot();
        let geometry = self.geometry_mut(g);
        assert!(
            !matches!(geometry.kind.0, 8 | 9),
            "the directed identity in DCM2_geometry::reset_transform_to_start (0x5b5500) comes with task B.5"
        );
        geometry.slots.slots[v].set_identity();
    }
}
