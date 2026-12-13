//! The node functions of the resolve stage: the bond state, the resolvable test, the resolve level, the node
//! resolve, and the s index (notes sections 33, 35, 104, 108, 114, and 115).
//!
//! The slice has points, lines, and circles with the constraints of one or two geometries. A path of the original
//! that the slice cannot reach stops with a panic that names the task that ports it. The comments give the
//! condition that makes a call of the original a no-op for the slice.
//!
//! A bond stack of the original is a `Vec` here: the bottom is the item 0, and the top is the last item.
//! `DCM2_resolving_util::stack_active` (0x922ab0) pushes the active bonds from the head of the bond list. Thus
//! the top of the stack is the last active bond of the list.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::edit::status_slot;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::rigid_star::RigidStarData;
use super::{Partition, System};
use crate::construct::dispatch::{GeometrySolver, SolverGeometry};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_head, move_to_list, nodes_of};
use crate::model::view::ApplyState;
use crate::resolve::s_index::{SIndex, SIndexCase};

mod centre_test;
mod circle_s_index;
mod circles;
mod concentric;
#[cfg(test)]
mod equal_level_tests;
mod point_three;
mod split;
pub mod split_angular;
pub mod split_position;
#[cfg(test)]
mod tests;
mod unresolvable_circle;
mod variable_circle_set;

/// The internal status `RESOLVED` (`DCM2_node_status` 11).
pub const RESOLVED: i32 = 11;
/// The internal status 2 that `resolvable` and `not_resolvable` reject.
const STATUS_2: i32 = 2;
/// The mask of +488 that tells that the node has an s index for this pass.
pub const S_INDEX_SET: u32 = 0x2000_0000;
use super::dangling::DANGLING;
/// The mask of +488 that the equal parameter pruner sets.
pub(crate) const PRUNED: u32 = 2;
/// The bit of +296 of a d node that `n_constraints(true)` and `move_supports` skip.
const D_FLAG_2: u32 = 2;
/// The bit of +296 of a d node for a bond between two identical classes (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The bit of +296 of a d node for a rigid bond.
const D_RIGID: u32 = 0x100;
/// The d node type 25 (`CURVE_LENGTH`).
const CURVE_LENGTH: i32 = 25;
/// The bit of a root that `DCM2_roots::calculate` (0x948440) with the allowed roots 2 and
/// `DCM2_g_node::update_ambiguous_roots` (0x5f62b0) test.
const AMBIGUOUS_ROOT: i32 = 0x200;

/// Panic for a path of the original that the slice does not reach.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The angular freedoms of a geometry type: `angular_freedoms` (slot 83). 1 for the types 1, 3 to 10, 16, and
/// 26, 2 for 25, else 0.
pub(crate) const fn angular_freedoms(kind: GeometryKind) -> i32 {
    match kind.0 {
        1 | 3..=10 | 16 | 26 => 1,
        25 => 2,
        _ => 0,
    }
}

/// The internal freedoms of a geometry type: `internal_freedoms` (the table at 0xb97c60). 1 for the types 2, 7, 8,
/// 16, and 17, 2 for 3, 9, and 25, else 0.
pub(crate) const fn internal_freedoms(kind: GeometryKind) -> i32 {
    match kind.0 {
        2 | 7 | 8 | 16 | 17 => 1,
        3 | 9 | 25 => 2,
        _ => 0,
    }
}

/// The type bits of the curves of `count_active` (0x923070): the mask 0x3C0070, the types 4 to 6 and 18 to 21.
const CURVE_TYPES: u32 = 0x3C_0070;
/// The key of option 17501 (`FV75_SYMMETRY_DISTANCE_SOLVING`, 1 by default): `s_index_from_two` (0x58b650) of a star
/// bond.
const SYMMETRY_DISTANCE_SOLVING: i32 = 17501;
/// The key of option 17402 (`FPOINT_ON_PERP_LINES_55074`, 1 by default): the case 4 of a point between two
/// perpendicular lines in `calculate_s_index` (0x90fa80).
const POINT_ON_PERPENDICULAR_LINES: i32 = 17402;
/// The d node type 72 (`EQUAL_T`) of the walk of `collect_bonds_on_equal_t` (0xb10010)
const EQUAL_T: i32 = 72;

/// `DCM2_g_node::free()` (0x5e5510) of the fixed state +140 `state`: more than 1 as an unsigned compare, thus a
/// negative state is free. O(1).
const fn g_free(state: i32) -> bool {
    state < 0 || state > 1
}

/// Return `true` for a circle: the types 2 (`CIRCLE`) and 12 (`FIXED_RADIUS_CIRCLE`).
const fn is_circle(kind: GeometryKind) -> bool {
    kind.0 == 2 || kind.0 == 12
}

/// The counts of `DCM2_resolving_util` (constructor 0x9226d0, `count_active` 0x923070). Each field gives its
/// offset and the name of notes section 108.2.
#[derive(Clone, Default, Debug)]
pub struct ResolvingUtil {
    /// The bonds of the util stack (+1040 and +1048). The top is the last item.
    pub bonds: Vec<Id<Bond>>,
    /// c75, the type 75 (`T_CURVATURE`) (+1068)
    pub c75: i32,
    /// c80, the type 80 (+1072)
    pub c80: i32,
    /// c7x, the curve types 73 to 80 (+1076)
    pub c7x: i32,
    /// dof, the freedoms (+1080)
    pub dof: i32,
    /// pos, the position freedoms (+1084)
    pub pos: i32,
    /// ang, the angular freedoms (+1088)
    pub ang: i32,
    /// int, the internal freedoms (+1092)
    pub int: i32,
    /// D, the constraints that set the position (+1096)
    pub d: i32,
    /// Ac, the angle bonds (+1100)
    pub ac: i32,
    /// C, the constraints of the bonds to a circle centre (+1104)
    pub c: i32,
    /// V, the bonds with a variable (+1108)
    pub v: i32,
    /// Er, the types 12 (`EQUAL_RADIUS`) and 75 (+1112)
    pub er: i32,
    /// Dep, the types 15, 24, and 55 (+1116)
    pub dep: i32,
    /// p1, the type 46 where the node is the first end (+1132)
    pub p1: i32,
    /// p2, the type 46 where the node is the other end, and the type 71 (+1136)
    pub p2: i32,
    /// e2, the internal equal parameter values of p2 (+1144)
    pub e2: i32,
    /// Ic, the internal constraints (+1148)
    pub ic: i32,
    /// St, the star bonds (+1152)
    pub st: i32,
    /// The alt argument of `resolvable` (not a field of the original util): `None` if the caller gives no alt.
    /// `resolvable` writes the node itself, and `resolvable_within_set` (0x9014c0) writes the head of the set for the
    /// code 6.
    pub alt: Option<Id<GNode>>,
    /// c66, the bonds of the type 66 (+1124)
    pub c66: i32,
    /// The geometry type of the partner of a `PARAMETER_VALUE` or of the parametric of a t star (+1156). `None` is
    /// the start value 23 (the constructor writes the qword 0x1700000000 at +1152).
    pub pv_partner_type: Option<i32>,
    /// c73, the type 73 of a curve (+1064)
    pub c73: i32,
    /// e1, the internal equal parameter values of p1 (+1140)
    pub e1: i32,
    /// The offsets of the node of `resolvable` (not a field of the original util, the locals of 0x90a110):
    /// `unresolved_offsets` (line 194), and `true` if the last offset of the tree is fixed or frozen (line 218)
    pub offsets: (bool, bool),
    /// `true` if the caller of `resolvable` gives the bonds (the argument a4 of 0x90a110, which `load_bonds` reads):
    /// then the label WITHIN does not ask `resolvable_dangling`.
    pub loaded: bool,
    /// The stack of the caller of `resolvable` after `resolvable_dangling` (0x9052a0) in a localised mode, with the
    /// bottom first, or `None` if the stack keeps the bonds of `stack_active`.
    pub out_stack: Option<Vec<Id<Bond>>>,
}

/// One end of a bond for the level rules of section 114: the bond, its d node, and the partner node.
#[derive(Clone, Copy, Debug)]
struct End {
    /// The d node of the bond (h +56)
    d: Id<DNode>,
    /// The g node at the other end (h +64, then +8 and +24). The tests of `resolvable` (slot 165), `support_resolvable`,
    /// `divide_support`, `constrained_to`, and slot 151 read its graph node (`DCM2_h_node::graph_node`, the set of a
    /// member: [`System::graph_node`]), and the type and class tests read the node itself.
    other: Id<GNode>,
}

impl<F: Application> System<F> {
    /// Return the active bonds of a g node: the first (active count, +16) bonds of the list +168 from the head.
    /// O(n).
    #[must_use]
    pub fn active_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let count = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        let list = self.g_nodes[g].bonds;
        nodes_of(&self.bonds, &self.bond_lists, list)
            .into_iter()
            .take(count)
            .collect()
    }

    /// `DCM2_g_node_util::has_shaping_constraints(g)` (0x603940): `false` for a point (the type 0). Else `true` if
    /// the d node of an active bond of `g` is a shaping constraint (`DCM2_d_node::shaping_constraint`, the types 49
    /// to 54 and 56 to 59) or has the type 73, 75, 76, 77, or 80 (the mask −158 of the types 73 to 80). O(b) in the
    /// bonds.
    #[must_use]
    pub fn has_shaping_constraints(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind.0 == 0 {
            return false;
        }
        self.active_bonds(g).into_iter().any(|h| {
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            Self::shaping_constraint(kind) || matches!(kind, 73 | 75..=77 | 80)
        })
    }

    /// `DCM2_g_node_util::has_curve_length_constraints(g)`: `false` for a point (the type 0). Else `true` if the d
    /// node of an active bond of `g` has the type 25 (`CURVE_LENGTH`). O(b) in the bonds.
    #[must_use]
    pub fn has_curve_length_constraints(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind.0 == 0 {
            return false;
        }
        self.active_bonds(g)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].kind.0 == 25)
    }

    /// Return the node at the other end of a bond: `DCM2_h_node::graph_node(h +64)`.
    ///
    /// # Panics
    ///
    /// If the bond has no pair. Each bond of a d node of two geometries has one.
    #[must_use]
    pub fn other_node(&self, h: Id<Bond>) -> Id<GNode> {
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        self.bonds[pair].g_node
    }

    /// `DCM2_h_node::passify()` (0x61db80): the bond goes to the tail of its list, gets the passive state (+52 = 1),
    /// and the active count (+16) of the list decreases by 1. A passive bond does not change. O(1).
    ///
    /// First the bond item of the type classes (`tc_h_node`) becomes passive, also for a passive bond
    /// (`passify_tc_item_of_bond` of the type classes).
    pub fn passify_bond(&mut self, h: Id<Bond>) {
        self.passify_tc_item_of_bond(h);
        if self.bonds[h].passive {
            return;
        }
        let g = self.bonds[h].g_node;
        let list = self.g_nodes[g].bonds;
        let head = self.bond_lists[list].head();
        // `DCM2_node::move_to_tail` (0x7307d0): put the node before the head. If the node is the head, the next
        // node becomes the head.
        let after = if head == Some(h) {
            self.bonds[h].links.next().filter(|&n| n != h)
        } else {
            head
        };
        if let Some(after) = after {
            move_to_list(&mut self.bonds, &mut self.bond_lists, h, Some(list), Some(after));
        }
        self.bonds[h].passive = true;
        self.g_nodes[g].bond_counts.0[0] -= 1;
    }

    /// `DCM2_h_node::activate()` (0x61dbf0): a passive bond goes to the head of its list, gets the active state,
    /// and the active count (+16) increases by 1. First the bond item of the type classes becomes active
    /// (`activate_tc_item_of_bond` of the type classes). O(1).
    pub fn activate_bond(&mut self, h: Id<Bond>) {
        self.activate_tc_item_of_bond(h);
        if !self.bonds[h].passive {
            return;
        }
        move_to_head(&mut self.bonds, &mut self.bond_lists, h);
        self.bonds[h].passive = false;
        let g = self.bonds[h].g_node;
        self.g_nodes[g].bond_counts.0[0] += 1;
    }

    /// The internal status of a node in the slot of the apply-transforms state: `DCM2_s_node::status` (0x9d6f90).
    pub(super) fn g_status(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// The internal status of a d node: `DCM2_s_node::status` (0x9d6f90).
    pub(super) fn d_status(&self, d: Id<DNode>) -> i32 {
        self.d_nodes[d].s_status[status_slot(self.globals.apply_state.0)]
    }

    /// `DCM2_g_node::set_status(st, false)` (slot 29, 0x930f20): the statuses 4, 5, 14, and 15 do not change the
    /// node. The others go into the slot of the apply-transforms state.
    pub fn set_node_status(&mut self, g: Id<GNode>, status: i32) {
        if matches!(status, 4 | 5 | 14 | 15) {
            return;
        }
        let k = status_slot(self.globals.apply_state.0);
        self.g_nodes[g].s_status[k] = status;
    }

    /// `DCM2_d_node::set_status(st, false)` (slot 29, 0x4132e0): `DCM2_s_node::set_status` (0x9d6660). The status
    /// `NOT_RESOLVABLE` also notifies the partition, which the slice does not reach.
    pub(crate) fn set_d_status(&mut self, d: Id<DNode>, status: i32) {
        let k = status_slot(self.globals.apply_state.0);
        self.d_nodes[d].s_status[k] = status;
    }

    /// `DCM2_r_node::set_status(st, false)` (slot 29, 0x942a30): `DCM2_s_node::set_status` (0x9d6660). O(1).
    pub(crate) fn set_r_status(&mut self, r: Id<crate::system::nodes::RNode>, status: i32) {
        let k = status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = status;
    }

    /// `n_internal_constraints()` (slot 200, 0x5e74d0): the sum of `n_constraints` (slot 64) of the r nodes of the
    /// first (active count) radius bonds of +176, or 0 without a list. `DCM2_r_node::n_constraints` (0x93dd30) gives
    /// 1, thus with no renormalise r node ([`Self::renormalise_n_constraints`]) the result is the active count. O(b)
    /// in the radius bonds. A set g node has its own slot 200 ([`Self::set_n_internal_constraints`]).
    #[must_use]
    pub fn n_internal_constraints(&self, g: Id<GNode>) -> i32 {
        if self.is_app_set(g) {
            return self.set_n_internal_constraints(g);
        }
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return 0;
        };
        let n = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(n)
            .map(|h| self.renormalise_n_constraints(self.radius_bonds[h].r_node).unwrap_or(1))
            .sum()
    }

    /// The rows of a d node: `DCM2_d_node::n_constraints` (slot 64), the dword +248.
    pub(super) fn d_rows(&self, d: Id<DNode>) -> i32 {
        self.d_nodes[d].rows
    }

    /// Slot 204 (`angle(false)`, vtable +1632) of a d node: [`Self::slot_204_angle`]. O(1).
    ///
    /// Each call of `angle` in the original is virtual: no function calls the base `DCM2_d_node::angle` (0x3fe120)
    /// directly (the decompiled library has no reference to it other than its own body). Thus a star d node of a
    /// rigid star gives `DCM2_rigid_star_d_node::angle` (0x9cb970) also here.
    pub(super) fn d_angle(&self, d: Id<DNode>) -> bool {
        self.slot_204_angle(d)
    }

    /// The base `DCM2_d_node::angle(false)` (slot 204, 0x3fe120): the types 1, 4, 5, and 63. O(1).
    fn base_d_angle(&self, d: Id<DNode>) -> bool {
        matches!(self.d_nodes[d].kind.0, 1 | 4 | 5 | 63)
    }

    /// The data of the rigid star of a star d node: the star g node at the other end of the d node (the slots 279 and
    /// 280, `star_node` and `rigid_star_node`), if it is a rigid star (a symmetry, pattern, 2D pattern, or equal
    /// relative transform star). `None` for each other d node, also for a star d node of a midpoint star. O(1).
    pub(super) fn rigid_star_data_of_d(&self, d: Id<DNode>) -> Option<RigidStarData> {
        self.star_of_d(d).and_then(|star| self.g_nodes[star].rigid_star)
    }

    /// Slot 204 (`angle(false)`) of a d node. O(1).
    ///
    /// The star d nodes of the four rigid stars have `DCM2_rigid_star_d_node::angle` (0x9cb970): the result is `true`
    /// if `an_angular_geometry(false)` (0x5913e0) of the g node of the first bond is `true` and the component of the
    /// star (+552) is 2 (the angle only). Each other d node has the base function (0x3fe120), also the star d node of
    /// a midpoint star (its vtable 0xdf3be0 does not override slot 204).
    pub(crate) fn slot_204_angle(&self, d: Id<DNode>) -> bool {
        match self.rigid_star_data_of_d(d) {
            Some(rigid) => {
                let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                self.an_angular_geometry(first) && rigid.component == 2
            }
            None => self.base_d_angle(d),
        }
    }

    /// Slot 303 (`active_angle_component`) of a d node. O(1).
    ///
    /// The star d nodes of the four rigid stars have `DCM2_rigid_star_d_node::active_angle_component` (0x9cb510):
    /// `DCM2_rigid_star_node::active_angle` (0x9318f0) of the star, the component 2 or 3. Each other d node has the
    /// base function (0x3fe240), which gives `false`.
    ///
    /// Measured with `gdb` in the generated model of the seed 19491 (the profile `comsol`): slot 303 of the
    /// AXIS_SYMMETRY (41) d node of a symmetry star (vtable 0xe1da40) is 0x9cb510.
    pub(crate) fn active_angle_component(&self, d: Id<DNode>) -> bool {
        self.rigid_star_data_of_d(d).is_some_and(RigidStarData::active_angle)
    }

    /// Slot 304 (`active_centre_component`) of a d node. O(1).
    ///
    /// The star d nodes of the four rigid stars have `DCM2_rigid_star_d_node::active_centre_component` (0x9cb590):
    /// `DCM2_rigid_star_node::active_centre` (0x9319d0) of the star. Each other d node has the base function
    /// (0x3fe240), which gives `false`.
    pub(crate) fn active_centre_component(&self, d: Id<DNode>) -> bool {
        self.rigid_star_data_of_d(d).is_some_and(RigidStarData::active_centre)
    }

    /// `DCM2_d_node::effective_type()` (slot 155, 0x3ff0d0): `DCM2_dm_effective_type` of the dimension data.
    pub(super) fn d_effective_type(&self, d: Id<DNode>) -> ConstraintKind {
        crate::measure::residual::effective_type(self.d_nodes[d].kind)
    }

    /// `DCM2_g_node::n_constraints(active)` (0x5e73f0): `n_internal_constraints` plus the rows of the first (active
    /// count) bonds of +168. With `active`, a bond whose d node has the bit 2 at +296 does not count. O(n).
    #[must_use]
    pub fn n_constraints(&self, g: Id<GNode>, active: bool) -> i32 {
        let mut sum = self.n_internal_constraints(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if active && self.d_nodes[d].flags & D_FLAG_2 != 0 {
                continue;
            }
            sum += self.d_rows(d);
        }
        sum
    }

    /// `DCM2_g_node::n_radial_constraints()` (0x5e7540): `n_internal_constraints` (slot 200) plus 1 if the d node of
    /// one of the first (active count) bonds of +168 is an EQUAL_RADIUS (12) or a T_CURVATURE (75). O(n).
    #[must_use]
    pub fn n_radial_constraints(&self, g: Id<GNode>) -> i32 {
        let radial = self
            .active_bonds(g)
            .into_iter()
            .any(|h| matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 12 | 75));
        self.n_internal_constraints(g) + i32::from(radial)
    }

    /// `DCM2_h_node::would_be_to_circle_centre(h, a1)` (0x61dd10): `a1` is a circle, and the node of `h` is an alias
    /// point ([`Self::a_alias_point`]), or slot 209 (`to_circle_centre`) of the d node with the node of `h` gives
    /// `true`:
    ///
    /// - `DCM2_d_node::to_circle_centre` (0x400d40): `true` for a CONCENTRIC bond to a circle. The types 40 to 64 use
    ///   a table (task B.4).
    /// - `DCM2_renormalise_d_node::to_circle_centre` (0x3fe3d0): `true` for each bond to a circle (the types 2 and 12).
    ///
    /// Measured with `gdb` in the COMSOL seed 31168: the circle with a renormalised DISTANCE (vtable of
    /// `DCM2_renormalise_d_node`) to a line gives `true`, also with no radius dimension.
    pub(crate) fn would_be_to_circle_centre(&self, h: Id<Bond>, a1: Id<GNode>) -> bool {
        if !is_circle(self.geometry(a1).kind) {
            return false;
        }
        let own = self.bonds[h].g_node;
        if self.a_alias_point(own) {
            return true;
        }
        let d = self.bonds[h].d_node;
        if !is_circle(self.geometry(own).kind) {
            return false;
        }
        if self.split_nodes.renormalised.contains_key(&d) {
            return true;
        }
        match self.d_nodes[d].kind.0 {
            2 => true,
            40..=64 => not_in_slice("DCM2_d_node::to_circle_centre of a star type", 0x40_0d40, "B.4"),
            _ => false,
        }
    }

    /// `DCM2_g_node::a_alias_point()` (0x5e6860): `true` for a point (type 0). A circle (type 2 or 12) is an alias
    /// point if its freedoms (+136) are less than 0, if the freedoms minus `n_internal_constraints` (slot 200) are not
    /// 3, or if its fixed state (+140, an unsigned compare) is 1 or less. The other types give `false`. O(1).
    ///
    /// Thus a circle with a fixed radius, or a fixed or frozen circle, is an alias point, but a variable circle is not.
    #[must_use]
    pub fn a_alias_point(&self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind;
        if kind == GeometryKind::POINT {
            return true;
        }
        if !is_circle(kind) {
            return false;
        }
        let node = &self.g_nodes[g];
        // The original reads +136 as a signed dword: a value of more than `i32::MAX` is less than 0 there.
        let freedoms = i32::try_from(node.freedoms).unwrap_or(-1);
        freedoms < 0
            || freedoms - self.n_internal_constraints(g) != 3
            || u32::try_from(node.fixed.0).is_ok_and(|fixed| fixed <= 1)
    }

    /// `DCM2_g_node::a_variable_circle()` (0x5e67d0, notes section 115.3): a circle with 3 freedoms, no radius
    /// constraint, and no `EQUAL_RADIUS` (12) or type 75 bond. Slot 115 is false for an application node, and true
    /// for a radius child (0x35c7c0 gives 1), which thus is not a variable circle. A position child has the base slot
    /// 115 (`false`), and its `EQUAL_RADIUS` to the parent makes it not a variable circle. O(n).
    #[must_use]
    pub fn a_variable_circle(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        if !is_circle(self.geometries[node.geometry].kind) || node.freedoms != 3 || node.radius_child() {
            return false;
        }
        let mut c = self.n_internal_constraints(g);
        let radial = self
            .active_bonds(g)
            .into_iter()
            .any(|h| matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 12 | 75));
        if radial {
            c += 1;
        }
        c == 0
    }

    /// `DCM2_g_node::equivalent(a, b)` (0x48cd40, notes section 115.3). O(1).
    ///
    /// The two nodes must have the same class alias (slot 3 of the geometry), and the type of `a` must be 17 or less.
    /// For the types 0, 2, 12, and 17 (the mask 0x21005), the concentric class (+152, written by `prune_equivalent`)
    /// decides: a class that is not 0 and is the class of `b` gives `true`. For the types 1 and 16 (the mask 0x10002),
    /// the parallel class (+148) decides in the same way. Else the result is `a == b`. The other types are never
    /// equivalent, also to themselves.
    #[must_use]
    pub fn equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (ka, kb) = (self.geometry(a).kind, self.geometry(b).kind);
        if ka.class_alias() != kb.class_alias() || ka.0 > 17 {
            return false;
        }
        let slot = match ka.0 {
            0 | 2 | 12 | 17 => 1,
            1 | 16 => 0,
            _ => return false,
        };
        let class = self.g_nodes[a].classes[slot];
        (class != 0 && class == self.g_nodes[b].classes[slot]) || a == b
    }

    /// The constructor of `DCM2_resolving_util` (0x9226d0), then `stack_active` (0x922ab0) and `count_active`
    /// (0x923070) for the types of the slice. O(n).
    ///
    /// # Panics
    ///
    /// For the types 7 to 11 and 14 (task B.5), for the bond type 71 (task K.5), for the bond type 46 of a star g
    /// node (task B.3), and where the loop of a curve (the types 4 to 6 and 18 to 21, `count_active_curve`) panics.
    #[must_use]
    pub fn resolving_util(&self, g: Id<GNode>) -> ResolvingUtil {
        self.resolving_util_of_bonds(g, self.active_bonds(g))
    }

    /// The util of [`Self::resolving_util`] with the bonds of `load_bonds(stack)` (0x922cf0) in place of
    /// `stack_active`: `bonds` is in the sequence of the pushes onto the util stack, and the top of the stack is the
    /// last item. `load_bonds` reads its argument from the top and pushes each bond, thus the sequence of the util is
    /// the opposite of the sequence of the argument. O(n).
    ///
    /// # Panics
    ///
    /// As [`Self::resolving_util`].
    #[must_use]
    pub fn resolving_util_of_bonds(&self, g: Id<GNode>, bonds: Vec<Id<Bond>>) -> ResolvingUtil {
        let node = &self.g_nodes[g];
        let kind = self.geometries[node.geometry].kind;
        let dof = i32::try_from(node.freedoms).unwrap_or(i32::MAX);
        let (ang, int) = (angular_freedoms(kind), internal_freedoms(kind));
        let mut u = ResolvingUtil {
            bonds,
            dof,
            pos: dof - ang - int,
            ang,
            int,
            ic: self.n_internal_constraints(g),
            ..ResolvingUtil::default()
        };
        // An ellipse: `count_active` returns at once (decompiled lines 41 and 42). A pattern node (the types 16 and 17)
        // is not in the masks 0x3C0070 and 0x1005, and it is not a line: `count_active` returns after the V counts
        // (decompiled lines 203 to 207).
        if kind.0 == 3 {
            return u;
        }
        // V counts first (decompiled lines 43 to 75): the bonds with a variable (the cf node at d +128) or an internal
        // equal dimension (d +288), then the radius bonds (+176) from the head, as many as the count +16 of the list,
        // whose r node has a cf node (+128). Measured with `gdb` in the first `DCM_dynamic_evaluateg` of the wide model
        // of the seed 18762: the circle 33 with an EQUAL_RADIUS gets V = 1 from the r node with a variable of its
        // radius bond, and `locally_numerical_resolvable(1)` gives 23. Measured in
        // `x2_comsol_params` (step 130): the point 9 with the DISTANCE 47 of the parameter M.
        // Measured with `gdb` in the step 362 of `x2_comsol_polygon`: the original gives V = 1 to the ends of the
        // internal distances, and each such call of `locally_numerical_resolvable` gives 0. In the first `re_evaluate`
        // of `b4_equal_distance`, the point 2 gets V = 1, `locally_numerical_resolvable` (0x909090) gives 23, and the
        // local `mark_resolved` (0x683c90) calls `always_solve` (0xab83a0). The local subdiagram has the point 2 as
        // its member, the fixed point 1, and the v records of the DISTANCE 1 and of the internal distance 3 (the
        // equal size is not a member). In the step 538 of `x2_comsol_polygon`, each call with V > 0 up to the
        // split-off (the abort count 2650) gives 0, and `coupled_constraints` gives 0 in each call. After the
        // split-off, the node with the creation number 46 (V = 1, the abort count 2710) gives 23.
        let variable_bonds = u.bonds.iter().filter(|&&h| {
            let d = self.bonds[h].d_node;
            self.dimension_has_variable(d) || self.an_internal_equal_dimension(d)
        });
        u.v = i32::try_from(variable_bonds.count()).expect("the bond count fits in an int");
        u.v += self.radius_bonds_with_variable(g);
        // A variable g node (the type 13, for example the rho variable of a conic) is also not in the two masks and not
        // a line: the same return (decompiled lines 203 to 207).
        if kind.0 > 21 || matches!(kind.0, 13 | 16 | 17) {
            return u;
        }
        if u32::try_from(kind.0).is_ok_and(|t| (1_u32 << t) & CURVE_TYPES != 0) {
            self.count_active_curve(&mut u);
            return u;
        }
        // `stack_active` (0x922ab0) pushes each bond below the last one (the top pointer +1040 decreases), and
        // `count_active` reads the array from the top pointer. Thus the loop starts at the top of the stack: the last
        // active bond of the list. The order changes the counts of a line, whose loop can stop early. Measured with
        // `gdb` in the seed 19491 (the profile `comsol`): the list (PARALLEL, AXIS_SYMMETRY) gives the array
        // (AXIS_SYMMETRY, PARALLEL).
        for &h in u.bonds.clone().iter().rev() {
            let d = self.bonds[h].d_node;
            let t = self.d_nodes[d].kind.0;
            match (kind.0, t) {
                (0 | 1 | 2 | 12, 46) => {
                    // The first end of a PARAMETER_VALUE ends the loop (decompiled lines 278 to 284 and 358 to 363).
                    if self.count_parameter_value(&mut u, h, kind.0 != 1) {
                        return u;
                    }
                }
                (_, 46) => not_in_slice("the type 46 of count_active", 0x92_3070, "B.3"),
                (_, 71) => not_in_slice("the type 71 of count_active", 0x92_3070, "K.5"),
                (15, _) => not_in_slice("count_active of a star g node", 0x92_3070, "B.4"),
                (0 | 2 | 12, 12 | 75) => u.er += 1,
                (0 | 2 | 12, 15 | 24 | 55) | (1, 15 | 24) => u.dep += 1,
                (0 | 1 | 2 | 12, 80) => u.c80 += 1,
                (0 | 2 | 12, _) => {
                    let rows = self.d_rows(d);
                    u.d += rows;
                    // `DCM2_h_node::to_circle_centre(h)` (0x61dce0), not `would_be_to_circle_centre`: decompiled
                    // line 330 of 0x923070.
                    if self.to_circle_centre(h) {
                        u.c += rows;
                    }
                    // Slot 324 (`star_d_node`) is not null for a star d node (decompiled line 332).
                    if self.star_of_d(d).is_some() {
                        u.st += 1;
                    }
                }
                (1, 75) => u.c75 += 1,
                (1, 73) => u.ac += 1,
                (1, _) => {
                    // Slot 204 (`angle(false)`) first, then slot 303 (`active_angle_component`, LABEL_67 of the
                    // decompiled text): an active angle component counts in Ac, and the other rows in D.
                    if self.slot_204_angle(d) {
                        u.ac += 1;
                    } else if self.active_angle_component(d) {
                        u.ac += 1;
                        u.d += self.d_rows(d) - 1;
                    } else {
                        u.d += self.d_rows(d);
                    }
                }
                _ => not_in_slice("count_active of a set, a size, or a vector", 0x92_3070, "B.5"),
            }
            // `LABEL_44` of the loop of a line: the test follows each bond.
            if kind.0 == 1 && (u.d > 2 || (u.d == 2 && u.ac > 0)) {
                break;
            }
        }
        u
    }

    /// The second V loop of `count_active` (0x923070, decompiled lines 60 to 75): the count of the radius bonds of `g`
    /// (the list +176) whose r node (`DCM2_hr_node::radius_node`) has a cf node (+128). The walk starts at the head and
    /// stops after the count +16 of the list, thus it skips the passive bonds at the tail. O(k) in the radius bonds.
    fn radius_bonds_with_variable(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return 0;
        };
        let mut h = self.radius_bond_lists[list].head();
        let (mut i, mut v) = (0, 0);
        while i < node.radius_bond_counts.0[0] {
            let Some(cur) = h else { break };
            if self
                .v_variable_g(super::nodes::VNode::R(self.radius_bonds[cur].r_node))
                .is_some()
            {
                v += 1;
            }
            h = self.radius_bonds[cur].links.next();
            i += 1;
        }
        v
    }

    /// The loop of `count_active` (0x923070, decompiled lines 80 to 201) for a curve: the types of the mask 0x3C0070
    /// (4 to 6 and 18 to 21). O(n) in the bonds of the util.
    ///
    /// For each bond, from the top of the stack (the last active bond of the list, as in the loop of a line):
    ///
    /// 1. The types 73 to 80 other than 74, 78, and 79 (the mask −158 of `_bittest64`) give c7x + 1 (+1076). Then 75
    ///    gives c75 + 1 and 80 gives c80 + 1, with no other count. 73 gives c73 + 1 (+1064), and the other types go to
    ///    step 2.
    /// 2. Slot 204 (`angle(false)`, [`Self::slot_204_angle`]) gives Ac + 1.
    /// 3. A `PARAMETER_VALUE` (46) whose first bond is on the node gives p1 + 1, e1 + 1 if it is an internal equal
    ///    dimension (+288), and the partner type (+1156) of the g node of the other bond of its first bond. Else p2 + 1
    ///    and e2 + 1 for an internal equal dimension.
    /// 4. The type 66 gives c66 + 1, the types 15, 24, and 55 give Dep + 1, and the other types give D +
    ///    `n_constraints` (slot 64).
    ///
    /// After each bond, the loop stops when D is more than dof (+1080, the freedoms +136 of the node), or when D is dof
    /// and Ac is more than 0.
    ///
    /// # Panics
    ///
    /// For the type 71 (a t star, `DCM2_t_star::my_parametric`): task K.5.
    fn count_active_curve(&self, u: &mut ResolvingUtil) {
        /// The types 74, 78, and 79: the bits 1, 5, and 6 of −158 (0x…62).
        const NOT_C7X: i32 = 0x62;
        for &h in u.bonds.clone().iter().rev() {
            let d = self.bonds[h].d_node;
            let t = self.d_nodes[d].kind.0;
            let counted = if (73..=80).contains(&t) && NOT_C7X & (1 << (t - 73)) == 0 {
                u.c7x += 1;
                match t {
                    75 => {
                        u.c75 += 1;
                        true
                    }
                    80 => {
                        u.c80 += 1;
                        true
                    }
                    73 => {
                        u.c73 += 1;
                        false
                    }
                    _ => false,
                }
            } else {
                false
            };
            if !counted {
                match t {
                    _ if self.slot_204_angle(d) => u.ac += 1,
                    46 => {
                        let first = self.d_nodes[d].bonds[0];
                        let equal = self.d_nodes[d].equal.is_some();
                        if self.bonds[first].g_node == self.bonds[h].g_node {
                            u.p1 += 1;
                            u.e1 += i32::from(equal);
                            let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
                            u.pv_partner_type = Some(self.geometry(self.bonds[pair].g_node).kind.0);
                        } else {
                            u.p2 += 1;
                            u.e2 += i32::from(equal);
                        }
                    }
                    66 => u.c66 += 1,
                    71 => not_in_slice("count_active of a curve with a t star (the type 71)", 0x92_3070, "K.5"),
                    15 | 24 | 55 => u.dep += 1,
                    _ => u.d += self.d_rows(d),
                }
            }
            if u.d > u.dof || (u.d == u.dof && u.ac > 0) {
                break;
            }
        }
    }

    /// The `PARAMETER_VALUE` (46) bond `h` in the loops of `count_active` (0x923070) for a point or a circle (`point`)
    /// and for a line. Return `true` if `count_active` returns after the bond. O(1).
    ///
    /// The node is the first end if the g node of the first bond of the d node is the node of `h`. Then p1 + 1 (+1132),
    /// e1 + 1 (+1140) for an internal equal parameter value (+288), and `count_active` returns. Else D + 1, p2 + 1
    /// (+1136), and e2 + 1 (+1144) for +288 (`an_internal_equal_parameter_value` for a point,
    /// `an_internal_equal_dimension` for a line: the two read +288 of a d node of the type 46). A point also gives C +
    /// 1 if `to_circle_centre(h)`.
    fn count_parameter_value(&self, u: &mut ResolvingUtil, h: Id<Bond>, point: bool) -> bool {
        let d = self.bonds[h].d_node;
        let equal = i32::from(self.d_nodes[d].equal.is_some());
        if self.bonds[self.d_nodes[d].bonds[0]].g_node == self.bonds[h].g_node {
            u.p1 += 1;
            u.e1 += equal;
            return true;
        }
        u.d += 1;
        u.p2 += 1;
        u.e2 += equal;
        if point && self.to_circle_centre(h) {
            u.c += 1;
        }
        false
    }

    /// `DCM2_resolving_util::not_resolvable()` (0x922f90): `true` if a bond has a d node with the status 2, or if the
    /// g node of the bond is the dependee of its d node (`DCM2_d_node::dependee`, the types 15, 24, 55, and 66). The
    /// test of each bond follows the sequence of the original. O(n) in the bonds of the util.
    ///
    /// # Panics
    ///
    /// For the type 71: `DCM2_t_node::invalid_discontinuity` of the t star comes with task K.5.
    pub(super) fn util_not_resolvable(&self, u: &ResolvingUtil) -> bool {
        u.bonds.iter().any(|&h| {
            let d = self.bonds[h].d_node;
            if self.d_status(d) == STATUS_2 {
                return true;
            }
            if self.d_dependee(d) == Some(self.bonds[h].g_node) {
                return true;
            }
            if self.d_nodes[d].kind.0 == 71 {
                not_in_slice("not_resolvable of a t bond", 0x92_2f90, "K.5");
            }
            false
        })
    }

    /// `DCM2_g_node::internally_resolvable(u)` (slot 164, 0x8fee40, notes section 108.2). O(r) in the radius nodes.
    ///
    /// A circle (type 2) needs Ic + Er ≤ 1, and with Ic = 1 the r node of the radius bond at the head of the list +176
    /// must not depend on an inequality (the bit 0 of +228).
    pub(super) fn internally_resolvable(&self, g: Id<GNode>, u: &ResolvingUtil) -> bool {
        match self.geometry(g).kind.0 {
            12 => u.ic + u.er == 0,
            2 => u.ic + u.er <= 1 && (u.ic != 1 || !self.head_radius_depends_on_inequality(g)),
            3 => self.ellipse_internally_resolvable(g, u),
            _ => true,
        }
    }

    /// The bit 0 of +228 of the r node of the radius bond at the head of the list +176 of `g`
    /// (`DCM2_hr_node::radius_node`). O(1).
    fn head_radius_depends_on_inequality(&self, g: Id<GNode>) -> bool {
        let list = self.g_nodes[g]
            .radius_bonds
            .expect("a circle with an internal constraint has radius nodes (+176)");
        let head = self.radius_bond_lists[list]
            .head()
            .expect("a circle with an internal constraint has a radius bond");
        self.r_nodes[self.radius_bonds[head].r_node].depends_on_inequality
    }

    /// The case of an ellipse of `DCM2_g_node::internally_resolvable` (0x8fee40). O(r) for r radius nodes.
    ///
    /// Er (+1112) gives `false`. Ic (+1148) = 1 gives `true`, and Ic = 2 gives `true` if the radius nodes (g node +176)
    /// are one MAJOR_RADIUS (10) and one MINOR_RADIUS (11). Other values of Ic give `Ic == 0`.
    ///
    /// With Ic = 2, a radius node that depends on an inequality (the bit 0 of +228) gives `false` in the walk.
    fn ellipse_internally_resolvable(&self, g: Id<GNode>, u: &ResolvingUtil) -> bool {
        if u.er != 0 {
            return false;
        }
        match u.ic {
            1 => true,
            2 => {
                let list = self.g_nodes[g]
                    .radius_bonds
                    .expect("an ellipse with two internal constraints has radius nodes (+176)");
                let (mut major, mut minor) = (0, 0);
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                    if self.r_nodes[self.radius_bonds[h].r_node].depends_on_inequality {
                        return false;
                    }
                    match self.r_nodes[self.radius_bonds[h].r_node].kind.0 {
                        10 => major += 1,
                        11 => minor += 1,
                        _ => {}
                    }
                }
                minor == 1 && major == 1
            }
            ic => ic == 0,
        }
    }

    /// `DCM2_resolving_util::coupled_constraints()` (0x9237e0) of the util `u`. The bond array of the util (+1040)
    /// starts at the top of the stack of `stack_active`, thus the walk reads `u.bonds` from the last bond. Refer to
    /// [`Self::coupled_constraints_of`]. In the step 538 of `x2_comsol_polygon`, the original gives `false` in each
    /// call (measured with `gdb`).
    pub(crate) fn coupled_constraints(&self, u: &ResolvingUtil) -> bool {
        self.coupled_constraints_of(u.bonds.iter().rev().copied())
    }

    /// The body of `DCM2_resolving_util::coupled_constraints()` (0x9237e0) for the bond array `bonds`, in the read order
    /// of the original (from the top of the util stack). O(b·e) in the bonds and the e nodes of their variables.
    ///
    /// 1. A bond with an internal equal dimension (d +288, [`Self::an_internal_equal_dimension`]) counts its equal size
    ///    (slot 77). The first one is the reference. Each next one is different if the identity class (+144) of its
    ///    equal size is 0 or less, or if it is not the class of the reference.
    /// 2. Else a bond with a variable (d +128, `DCM2_v_node::variable_g`) reads the cf list (+344) of the variable.
    ///    If the stack is not empty, an e node of the cf list that is on the stack gives `true` at once. Then each cf
    ///    node whose v node is an e node (slot 4, `an_e_node`) pushes that e node (slot 69, `actual_e_node`). The cf
    ///    node of a d node is not an e node.
    /// 3. At the end, the result is `true` only if two or more bonds have an internal equal dimension, all of one
    ///    class, and their number is the count of the active hes nodes (+1064) of `DCM2_equal_size_util` of the
    ///    reference.
    ///
    /// The cf list of a public variable holds a cf node for each term (also a passive one, because `passify` only
    /// moves it to the tail), and the cf node of its d node. The cf list of the variable of a chain holds only the cf
    /// node of its d node.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::equal_size_util_counts`] (an equal size with identicals, task B.4).
    pub(crate) fn coupled_constraints_of(&self, bonds: impl Iterator<Item = Id<Bond>>) -> bool {
        let mut stack: Vec<Id<super::e_node::ENode>> = Vec::new();
        let mut reference: Option<Id<GNode>> = None;
        let (mut count, mut classes) = (0_usize, 0);
        for h in bonds {
            let d = self.bonds[h].d_node;
            if self.an_internal_equal_dimension(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal dimension has an equal size (slot 77)");
                match reference {
                    None => {
                        reference = Some(size);
                        (count, classes) = (1, 1);
                    }
                    Some(first) => {
                        count += 1;
                        let class = self.g_nodes[size].identity_class;
                        if class <= 0 || self.g_nodes[first].identity_class != class {
                            classes += 1;
                        }
                    }
                }
                continue;
            }
            let Some(v) = self.variable_of_dimension(d) else {
                continue;
            };
            let equations: Vec<_> = self.g_nodes[v]
                .public_variable
                .as_ref()
                .map(|data| data.equations.clone())
                .unwrap_or_default();
            if equations.iter().any(|e| stack.contains(e)) {
                return true;
            }
            stack.extend(equations);
        }
        match reference {
            Some(first) if count > 1 && classes == 1 => self.equal_size_util_counts(first).active_hes == count,
            _ => false,
        }
    }

    /// `DCM2_v_node::variable_g()` of the d node `d`: the variable of its cf node (+128), a public variable or the
    /// variable of a chain, or `None`. O(1) for a public variable, O(n) in the g nodes for a chain variable.
    #[must_use]
    pub fn variable_of_dimension(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        if let Some(&v) = self.dimension_variables.get(&d) {
            return Some(v);
        }
        self.g_nodes
            .iter()
            .find(|(_, g)| g.variable.as_ref().is_some_and(|data| data.d_node == d))
            .map(|(g, _)| g)
    }

    /// `DCM2_resolving_util::equivalent_supports(4, 5)` (0x924960, notes section 115.7) for the slice. O(1).
    fn equivalent_supports(&self, g: Id<GNode>, u: &ResolvingUtil) -> bool {
        if u.bonds.len() != 2 {
            return false;
        }
        let kind = self.geometry(g).kind;
        if kind.0 > 1 && (!is_circle(kind) || self.a_variable_circle(g)) {
            return false;
        }
        self.equivalent_support_pair(u)
    }

    /// The common part of `equivalent_supports` (0x924960, decompiled lines 65 to 150) for a util with two bonds: the
    /// partners of the two bonds are equivalent. O(1). Two MIDSTAR_CEN bonds go to `DCM2_midpt_star::equivalent`
    /// ([`Self::midpoint_stars_equivalent`]), and a DISTANCE with a MIDSTAR_CEN to
    /// [`Self::line_equivalent_to_midpoint_star`]. The other pairs with an effective type that is not 0 give `false`.
    pub(super) fn equivalent_support_pair(&self, u: &ResolvingUtil) -> bool {
        let [.., h1, h0] = u.bonds[..] else {
            return false;
        };
        let (s0, s1) = (self.other_node(h0), self.other_node(h1));
        let (e0, e1) = (
            self.d_effective_type(self.bonds[h0].d_node).0,
            self.d_effective_type(self.bonds[h1].d_node).0,
        );
        if e0 | e1 != 0 {
            return match (e0, e1) {
                (48, 48) => self.midpoint_stars_equivalent(s0, s1),
                (0, 48) => self.line_equivalent_to_midpoint_star(s0, s1),
                (48, 0) => self.line_equivalent_to_midpoint_star(s1, s0),
                _ => false,
            };
        }
        // Slot 325 gives no node for the slice. `shares_offset_tree` gives false with no offset tree.
        self.equivalent(s0, s1)
    }

    /// `DCM2_resolving_util::circle_resolvable_type()` (0x901340, notes section 115.6): the code of a circle `g` with
    /// the bonds k of the util. O(n) in the bonds.
    ///
    /// 1. Er (+1112) plus `n_radial_constraints` of the circle not 0, or no bond, gives 4.
    /// 2. The count of each bond with a d node that is not of the type 46: the type 71 counts w. Else a partner that
    ///    is an alias parametric (`an_alias_parametric`) counts a, and also c for a TANGENT (7) or a DISTANCE (0). A
    ///    point partner (the type 0) with a COINCIDENT (6) or a DISTANCE counts q.
    /// 3. With q = 2 and k = 3: 4 if c is 1, else 23 if a is more than 0, else 4.
    /// 4. Else with a more than 1 and k = 2: 23.
    /// 5. Else 23 if a is more than 0 and k is 3, or if w = 2 and k = 2. Else 4.
    ///
    /// Measured with `gdb` in the `matrix` seed 3284: the circle 14 with a TANGENT to the spline 12 and two DISTANCE
    /// bonds (k = 3, a = 1) gives 23, and its resolve is `locally_numerical_resolve`.
    fn circle_resolvable_type(&self, g: Id<GNode>, u: &ResolvingUtil) -> i32 {
        if u.er + self.n_radial_constraints(g) != 0 {
            return 4;
        }
        let k = u.bonds.len();
        if k == 0 {
            return 4;
        }
        let three = k == 3;
        let (mut alias, mut alias_tangent, mut points, mut w) = (0, 0, 0, 0);
        for &h in &u.bonds {
            let d = self.bonds[h].d_node;
            match self.d_nodes[d].kind.0 {
                46 => {}
                71 => w += 1,
                t => {
                    let partner = self.other_node(h);
                    if self.an_alias_parametric(partner) {
                        alias += 1;
                        if t == 7 || t == 0 {
                            alias_tangent += 1;
                        }
                    }
                    if self.geometry(partner).kind == GeometryKind::POINT && (t == 6 || t == 0) {
                        points += 1;
                    }
                }
            }
        }
        if points == 2 && three {
            return if alias_tangent == 1 || alias <= 0 { 4 } else { 23 };
        }
        if alias > 1 && k == 2 {
            return 23;
        }
        if (alias > 0 && three) || (w == 2 && k == 2) {
            23
        } else {
            4
        }
    }

    /// Slot 165 (`resolvable(alt, stack, want, stack)`) of the value g node `v`: the code. O(b) in the bonds of `v`.
    ///
    /// With n = `n_constraints(true)` (slot 199, the base 0x5e73f0) and f the freedoms (+136):
    ///
    /// - `DCM2_value_g_node::resolvable` (0xb7ae60, the scalar, the vector, and the curvature values): f counts if
    ///   the node is free (`DCM2_g_node::free`, 0x5e5510: +140 more than 1, unsigned), else 0. Less than n gives 0.
    ///   Slot 200 (`n_internal_constraints`, 0x5e74d0) counts the radius nodes, and a value g node has none, thus
    ///   the test of slot 164 does not occur. Else the code is 4.
    /// - `DCM2_t_value_g_node::resolvable` (0xb2f890): f counts if +140 is not 0. Not less than n gives 4. Else no
    ///   active cf node (`n_active_cf`), more than one active bond, and `DCM2_g_node::equal_t_resolvable(alt)`
    ///   (0xb102d0, [`Self::equal_t_resolvable`]) give 4 and the dword +292 = 1 (`set_bond_type`). Each other case
    ///   gives 0.
    ///
    /// The second result is the alt: the node itself, or the node of `equal_t_resolvable` with `alt`.
    fn value_g_node_resolvable(&mut self, v: Id<GNode>, alt: bool) -> (i32, Id<GNode>) {
        let t = self
            .value_node(v)
            .is_some_and(|data| data.kind == crate::system::value_nodes::ValueKind::T);
        let node = &self.g_nodes[v];
        let counts = if t { node.fixed.0 != 0 } else { g_free(node.fixed.0) };
        let freedoms = if counts {
            i32::try_from(node.freedoms).unwrap_or(i32::MAX)
        } else {
            0
        };
        if freedoms >= self.n_constraints(v, true) {
            return (4, v);
        }
        if t && self.n_active_cf(v) == 0 && self.g_nodes[v].bond_counts.0[0] > 1 {
            if let Some(w) = self.equal_t_resolvable(v, alt) {
                self.g_nodes[v].set_bond_type = 1;
                return (4, w);
            }
        }
        (0, v)
    }

    /// `DCM2_t_node::resolvable(alt, stack, want, stack)` (0xb02750), slot 165 of the three t node classes: the code
    /// and the alt. O(b) in the bonds of the t nodes of one equal t value.
    ///
    /// With F = `DCM2_g_node::free` (0x5e5510, 1 for +140 more than 1 unsigned, else 0) and n = slot 199
    /// (`DCM2_t_node::n_constraints`, 0xb02720: `n_active_cf` plus the base `n_constraints(true)`): n not more than
    /// F gives 4 and the node itself in the alt. Else no active cf node, more than one active bond, and
    /// `equal_t_resolvable` (0xb102d0) give 6 and the dword +292 = 1. Each other case gives 0.
    ///
    /// Measured with `gdb` in the `feat` sessions of the seeds 4078 and 4129: 801 and 531 calls, with the codes 0, 4,
    /// and 6 (24 calls with the code 6 in the seed 4129, each with no alt).
    ///
    /// `resolvable_from` does not call this function yet: a t node there takes the path of a plain geometry node, as
    /// before this port. Measured with the call in `resolvable_from` (task N02): the `feat` sessions of the seeds
    /// 356 and 4363 (which stop at the cached value of the compute, `compute.rs`) give a difference in the reads of
    /// the fixed line of a part child with no cache (seed 356, the entry 1094: the original reads
    /// `line_point(app#9)`, the port `line_direction(app#9)`). A named stop at the call moves 568 `feat` sessions to
    /// an earlier stop (119097 agreed entries fewer). The callers of slot 165 have no t node path for the codes (for
    /// example `DCM2_t_node::mark_resolved`, 0xaffbb0, with `stack_resolving_supports`). The next agent ports those
    /// callers, then calls this function from `resolvable_from`.
    pub fn t_node_resolvable(&mut self, t: Id<GNode>, alt: bool) -> (i32, Id<GNode>) {
        let free = i32::from(g_free(self.g_nodes[t].fixed.0));
        let cf = i32::try_from(self.n_active_cf(t)).unwrap_or(i32::MAX);
        let n = cf + self.n_constraints(t, true);
        if n <= free {
            return (4, t);
        }
        if cf == 0 && self.g_nodes[t].bond_counts.0[0] > 1 {
            if let Some(w) = self.equal_t_resolvable(t, alt) {
                self.g_nodes[t].set_bond_type = 1;
                return (6, w);
            }
        }
        (0, t)
    }

    /// `DCM2_g_node::equal_t_resolvable(alt)` (0xb102d0) of the node `g`: `Some` of the alt for the result `true`.
    /// O(b) in the bonds of the nodes of the `EQUAL_T` walk.
    ///
    /// More than one active bond and no active cf node are needed. `collect_bonds_on_equal_t(flag, stack, null)`
    /// ([`Self::collect_bonds_on_equal_t`]) must give `true` with one bond on the stack. With `alt`, the result is
    /// `true` and the alt is the node of that bond (`*(h +8) +24`). Without `alt`, the result is `true` only if that
    /// node is `g`, and the alt stays `g`.
    fn equal_t_resolvable(&self, g: Id<GNode>, alt: bool) -> Option<Id<GNode>> {
        if self.g_nodes[g].bond_counts.0[0] <= 1 || self.n_active_cf(g) != 0 {
            return None;
        }
        let mut flagged = std::collections::HashSet::new();
        let mut stack = Vec::new();
        if !self.collect_bonds_on_equal_t(g, &mut flagged, &mut stack, None) || stack.len() != 1 {
            return None;
        }
        let w = self.bonds[stack[0]].g_node;
        if alt { Some(w) } else { (w == g).then_some(g) }
    }

    /// `DCM2_g_node::collect_bonds_on_equal_t(flag, stack, skip)` (0xb10450 with its part 0xb10010) of the node `g`.
    /// O(b) in the bonds of the nodes of the walk.
    ///
    /// A node that is in the flag already, that is not free (`DCM2_g_node::free`), or that has an active cf node gives
    /// `false`. Else the walk of the active bonds of `g` from the head (the count +16 is read again after each bond):
    /// a bond of `skip` does not count, an `EQUAL_T` bond (the type 72) recurses into the node at its other end with
    /// its d node as `skip` (a `false` ends the walk with `false`), and each other bond goes onto the stack. A second
    /// bond on the stack gives `false`. The end of the walk gives `true`.
    fn collect_bonds_on_equal_t(
        &self,
        g: Id<GNode>,
        flagged: &mut std::collections::HashSet<Id<GNode>>,
        stack: &mut Vec<Id<Bond>>,
        skip: Option<Id<DNode>>,
    ) -> bool {
        if !flagged.insert(g) || !g_free(self.g_nodes[g].fixed.0) || self.n_active_cf(g) != 0 {
            return false;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == skip {
                continue;
            }
            if self.d_nodes[d].kind.0 == EQUAL_T {
                if !self.collect_bonds_on_equal_t(self.other_node(h), flagged, stack, Some(d)) {
                    return false;
                }
            } else {
                stack.push(h);
                if stack.len() > 1 {
                    return false;
                }
            }
        }
        true
    }

    /// `DCM2_g_node::locally_resolvable(alt, V)` (0x9095e0, notes section 115.9). The tests before
    /// `locally_numerical_resolvable` give 0 for the slice. Then [`Self::locally_numerical_resolvable`] (0x909090),
    /// `arc_height_resolvable` (0 with no arc height, measured with `gdb` in `x2_comsol_params`), and the tail call of
    /// `min_dist_ineq_resolvable` (0x90966b, [`Self::min_dist_ineq_resolvable`]).
    ///
    /// # Panics
    ///
    /// If `min_dist_ineq_resolvable` gives 31 (`min_dist_ineq_resolvable_s_index` and
    /// `min_dist_ineq_resolvable_resolve` are not in the slice), and for the panics of
    /// `locally_numerical_resolvable`.
    pub(super) fn locally_resolvable(&self, g: Id<GNode>, u: &ResolvingUtil) -> i32 {
        let code = self.locally_numerical_resolvable(g, u.v);
        if code != 0 {
            return code;
        }
        if self.min_dist_ineq_resolvable(g) != 0 {
            not_in_slice("the code 31 of min_dist_ineq_resolvable", 0x6f_0f40, "N.3 part l");
        }
        0
    }

    /// `DCM2_g_node_data::resolvable(alt, stack, want, null)` (0x90a110, notes sections 104.3 and 108.3) for the
    /// slice. `with_stack` tells if the caller gives a stack. The result is the code and the active bonds of the
    /// util. O(n) in the bonds.
    ///
    /// The gates that the slice passes: no hub, no set, no s node at +248, no spline set, no shaping or
    /// curve-length constraint, no scaling bond, and no offset. The caller gives no alt. In a localised mode with a
    /// stack, the code 4 of a point or a line, and the codes of a circle and of an ellipse, become 5 if
    /// `equally_local_pair_resolvable` (0x47b590) gives `true`.
    ///
    /// For the code 6 (a set, `resolvable_within_set`, 0x9014c0), the stack holds the supports of the set
    /// (`enquire_bonds`).
    pub fn resolvable(&mut self, g: Id<GNode>, want: bool, with_stack: bool) -> (i32, Vec<Id<Bond>>) {
        let (code, bonds, _) = self.resolvable_with(g, want, with_stack, false);
        (code, bonds)
    }

    /// `resolvable` with an alt argument when `alt` is `true`. The third result is the alt after the call: the node
    /// itself, the head of the set for the code 6, or the end of the chain that `star_set_resolvable` (0x921840)
    /// wrote (measured with `gdb` in the CAD seed 22683: the line cn 19 gives the code 10 with the end cn 6, and
    /// `move_now_resolvable_to_unknown_list` moves cn 6). O(n) in the bonds.
    pub fn resolvable_with(
        &mut self,
        g: Id<GNode>,
        want: bool,
        with_stack: bool,
        alt: bool,
    ) -> (i32, Vec<Id<Bond>>, Id<GNode>) {
        self.resolvable_from(g, want, with_stack, alt, None)
    }

    /// Slot 165 with the bonds of the caller: `resolvable(null, null, false, stack)`, as `resolvable_dangling`
    /// (0x9052a0) calls it. `bonds` is in the sequence of the pushes of `load_bonds` (0x922cf0). The result is the
    /// code. O(n) in the bonds.
    pub(super) fn resolvable_of_loaded_bonds(&mut self, g: Id<GNode>, bonds: Vec<Id<Bond>>) -> i32 {
        self.resolvable_from(g, false, false, false, Some(bonds)).0
    }

    /// The body of [`Self::resolvable_with`]: `loaded` holds the bonds of the argument a4 of 0x90a110, which replace
    /// `stack_active`. O(n) in the bonds.
    fn resolvable_from(
        &mut self,
        g: Id<GNode>,
        want: bool,
        with_stack: bool,
        alt: bool,
        loaded: Option<Vec<Id<Bond>>>,
    ) -> (i32, Vec<Id<Bond>>, Id<GNode>) {
        if self.g_nodes[g].value_node.is_some() {
            // Slot 165 of a value g node fills no stack.
            let (code, out) = self.value_g_node_resolvable(g, alt);
            return (code, Vec::new(), out);
        }
        if self.g_nodes[g].pgm_hub.is_some() {
            // Slot 165 of a hub (0x83fe10, 0x840080) fills no stack and writes no alt.
            return (self.hub_resolvable(g), Vec::new(), g);
        }
        if self.g_nodes[g].relative_transform.is_some() {
            // `DCM2_relative_transform_node::resolvable` (0x94b990) writes the node into the alt and fills no stack.
            return (self.relative_transform_resolvable(g), Vec::new(), g);
        }
        if self.g_nodes[g].chain.is_some() {
            return (self.chain_resolvable(g), Vec::new(), g);
        }
        if self.curve_length_solve_d_node(g).is_some() {
            // `DCM2_curve_length_solve_object::resolvable` (0x2f5470) writes the node into the alt.
            return (self.curve_length_solve_resolvable(g), Vec::new(), g);
        }
        if self.g_nodes[g].star.is_some() {
            return (self.star_resolvable(g), Vec::new(), g);
        }
        if self.g_nodes[g].pattern.is_some() {
            // Slot 165 of a pattern node (0x79eb20, 0x79e780) fills no stack.
            return (self.pattern_resolvable(g), Vec::new(), g);
        }
        if self.is_public_variable(g) {
            return (self.public_variable_resolvable(g), Vec::new(), g);
        }
        if self.is_app_set(g) {
            // Slot 165 of a set g node is its own function; the alt is the set itself.
            return (self.set_resolvable(g), Vec::new(), g);
        }
        assert!(
            self.g_nodes[g].variable.is_none(),
            "DCM2_variable_g_node::resolvable (0xb7c6c0) comes with task K.6c"
        );
        if self.g_nodes[g].offset_parent.is_some() {
            // Slot 4 of the node data of an offset node is its own function (0x769760).
            let (code, bonds) = self.offset_resolvable(g, with_stack);
            return (code, bonds, g);
        }
        self.g_nodes[g].flags &= !DANGLING;
        // Decompiled lines 100 thru 103: a rim node of a PGM loop with an active spoke to a hub that is not resolved
        // gives 0, and so does the point of a centroid with more than one active bond.
        let (by_hub, centroid) = self.actively_constrained_by_hub_but_not_centroid(g);
        let active = self.g_nodes[g].bond_counts.0[0];
        if by_hub || (centroid && active > 1) {
            return (0, Vec::new(), g);
        }
        self.g_nodes[g].set_bond_type = 5;
        // The chains of +248 (decompiled lines 119 to 133): a chain that is not `RESOLVED` gives 0.
        if self.g_nodes[g].chains.iter().any(|&c| self.g_status(c) != RESOLVED) {
            return (0, Vec::new(), g);
        }
        // Step 8: an active cf node (`n_active_cf`) gives the code of the local subdiagram.
        if self.n_active_cf(g) > 0 {
            return (self.local_subdiagram_resolvable(g), Vec::new(), g);
        }
        // Decompiled lines 177 to 185: without t nodes (or for a type other than 1, 2, and 12), a node with a shaping
        // constraint or a curve length gives `locally_numerical_resolvable(0)`.
        if (self.has_shaping_constraints(g) || self.has_curve_length_constraints(g))
            && !(matches!(self.geometry(g).kind.0, 1 | 2 | 12) && self.use_t_nodes(self.partition_of(g)))
        {
            return (self.locally_numerical_resolvable(g, 0), Vec::new(), g);
        }
        if self.g_status(g) == STATUS_2 {
            return (0, Vec::new(), g);
        }
        // `unresolved_offsets(null)` (0x76a510, decompiled line 194), and the last offset of the tree of the node
        // (`gather_offset_tree(.., true, false)`): `true` if it is fixed or frozen (+140 ≤ 1, line 218).
        let unresolved = self.unresolved_offsets(g);
        let tree = self.offset_tree(g);
        // Decompiled lines 200 thru 223: after the node itself (the first pop), a node of the tree with an active spoke
        // to a hub that is not resolved gives 0 (LABEL_48).
        if tree.iter().any(|&o| self.actively_constrained_by_hub_node(o)) {
            return (0, Vec::new(), g);
        }
        let last_fixed = tree
            .last()
            .is_some_and(|&o| self.g_nodes[o].fixed.0 <= FixedState::FROZEN.0);
        if self.g_nodes[g].fixed.0 <= FixedState::FROZEN.0 {
            // Step 13: `n_constraints(true)` (slot 199) ≤ 0 gives 4, if `curve_length_defining` (false in the port)
            // and the unresolved offsets are false (line 442).
            let code = if self.n_constraints(g, true) <= 0 && !unresolved {
                4
            } else {
                0
            };
            return (code, Vec::new(), g);
        }
        let mut u = match loaded {
            Some(bonds) => ResolvingUtil {
                loaded: true,
                ..self.resolving_util_of_bonds(g, bonds)
            },
            None => self.resolving_util(g),
        };
        u.alt = alt.then_some(g);
        u.offsets = (unresolved, last_fixed);
        let bonds = u.bonds.clone();
        let code = self.resolvable_tree(g, &mut u, want, with_stack);
        // The alt holds the last node that the tree wrote into it: the head of a set for the code 6
        // (`resolvable_within_set`), or the end of the chain of `star_set_resolvable` (0x921840), also for its code 0.
        let alt = u.alt.unwrap_or(g);
        // `resolvable_dangling` empties the stack of the caller in a localised mode, and fills it for a dangling node.
        if let Some(stack) = u.out_stack {
            return (code, stack, alt);
        }
        if code == 6 {
            // `enquire_bonds` (0x922e40) pushes the bonds of the util from its top.
            return (code, u.bonds.iter().rev().copied().collect(), alt);
        }
        (code, bonds, alt)
    }

    /// The tree of step 14 of `resolvable` (decompiled lines 225 to 437 of 0x90a110, notes section 108.3).
    fn resolvable_tree(&mut self, g: Id<GNode>, u: &mut ResolvingUtil, want: bool, with_stack: bool) -> i32 {
        let kind = self.geometry(g).kind;
        let t = kind.0;
        if self.util_not_resolvable(u) {
            return 0;
        }
        if (t == 1 && u.c75 > 0)
            || (is_circle(kind) && u.c80 > 0)
            || (u.c7x > 0 && t != 3 && !self.a_regenerated_parametric(g, false))
        {
            return 0;
        }
        // `point_on_t_tangency` (0x9250e0) is false without t nodes. The byte +489 mask 0x40 is clear in the slice.
        if self.g_nodes[g].flags & 0x4000 != 0 {
            return 4;
        }
        if u.dep > 0 && t == 0 {
            let one = u.dep == 1 && self.g_nodes[g].bond_counts.0[0] == 1;
            return if one { 4 } else { 0 };
        }
        // The offsets of the node (decompiled lines 261 thru 268): the last offset of the tree fixed or frozen gives 0
        // at once. Else an unresolved offset gives `resolvable_within_set` (the set kind 4 for a curve), and its code 0
        // goes to `locally_resolvable` (`LABEL_94`).
        let (unresolved, last_fixed) = u.offsets;
        if last_fixed {
            return 0;
        }
        if unresolved {
            let code = self.resolvable_within_set(g, u, with_stack);
            return if code != 0 { code } else { self.locally_resolvable(g, u) };
        }
        let ir = self.internally_resolvable(g, u);
        u.ic += u.er;
        // Decompiled lines 268 thru 278: with a stack, a bond of a v node that depends on an inequality
        // (`DCM2_resolving_util::any_inequalities`, 0x923b50) gives 0, unless the manager globals byte +252 and option
        // 10420 permit the analytical resolve of the linear inequalities.
        let analytical = self.linear_inequalities_analytical();
        // The code 0 sends the node to the numeric resolve with the inequality rows.
        if (with_stack && self.util_any_inequalities(u) && !analytical) || (u.p2 > u.e2 && u.e2 > 0) {
            return 0;
        }
        let localised = with_stack && matches!(self.partitions[self.partition_of(g)].mode, 4 | 5);
        if t == 3 {
            // A code other than 0 with a stack in a localised mode goes to `equally_local_pair_resolvable`
            // (decompiled lines 287 thru 301): `true` gives the code 5.
            let code = self.ellipse_resolvable(g);
            if code != 0 && localised && self.equally_local_pair_resolvable(g, &u.bonds) {
                return 5;
            }
            return code;
        }
        if (4..=6).contains(&t) {
            return self.parametric_resolvable(g, u);
        }
        if u.p1 > 0 {
            return 0;
        }
        if !ir {
            if t == 2 && u.ic > 0 && u.d > 0 && u.d <= u.pos {
                return if self.coupled_constraints(u) {
                    self.locally_resolvable(g, u)
                } else {
                    1
                };
            }
            return self.within(g, u, with_stack);
        }
        // `pos_only_allowed` (0x42dde0): `unfix_line_rotate` (0xb41140) clears it for a line with an angle to a fixed
        // node. A false goes to LABEL_99, the test below.
        if u.ac > u.ang && u.pos == u.d && self.pos_only_allowed(g) {
            return if self.coupled_constraints(u) {
                self.locally_resolvable(g, u)
            } else {
                1
            };
        }
        let s = u.ic + u.ac + u.d;
        if !is_circle(kind) {
            if s > u.dof || u.ang < u.ac || u.int < u.ic {
                return self.point(g, u, with_stack);
            }
            if !with_stack {
                return 4;
            }
            if self.coupled_constraints(u) {
                return self.locally_resolvable(g, u);
            }
            if self.equivalent_supports(g, u) {
                return self.point(g, u, with_stack);
            }
            // `LABEL_107`: in a localised mode, `equally_local_pair_resolvable` adds 1 to the code 4.
            if localised && self.equally_local_pair_resolvable(g, &u.bonds) {
                return 5;
            }
            return 4;
        }
        if s > u.dof || u.ang < u.ac || u.int < u.ic || u.pos < u.c {
            return self.two(g, u.d, u, want, with_stack);
        }
        if self.coupled_constraints(u) {
            return self.locally_resolvable(g, u);
        }
        if self.equivalent_supports(g, u) {
            return self.two(g, u.d, u, want, with_stack);
        }
        let r = self.circle_resolvable_type(g, u);
        if u.st > 0 && self.a_variable_circle(g) && u.d == 3 {
            return self.two(g, 3, u, want, with_stack);
        }
        if r == 0 {
            return self.two(g, u.d, u, want, with_stack);
        }
        // Decompiled lines 417 thru 425: in a localised mode, `equally_local_pair_resolvable` gives the code 5.
        if localised && self.equally_local_pair_resolvable(g, &u.bonds) {
            return 5;
        }
        r
    }

    /// The label TWO(x) of the tree (`LABEL_114`): the code 2 for a free circle, else POINT.
    fn two(&mut self, g: Id<GNode>, x: i32, u: &mut ResolvingUtil, want: bool, with_stack: bool) -> i32 {
        if x - u.c == u.int - u.ic && self.g_nodes[g].freedoms == 3 && want {
            return 2;
        }
        self.point(g, u, with_stack)
    }

    /// The label POINT of the tree (`LABEL_116`, decompiled lines 363 to 381): the codes 4 and 27 of a point, else
    /// WITHIN. A point with D = 4 and V = 4 gives 4 if `point_4ed_supports_ok` (0x924730,
    /// [`Self::point_4ed_supports_ok`]) is `true`. A point with D = 3 and V = 2 gives 27 if
    /// `two_equal_d_plus_one_resolvable` (0x9243a0) is `true`.
    fn point(&mut self, g: Id<GNode>, u: &mut ResolvingUtil, with_stack: bool) -> i32 {
        if self.geometry(g).kind == GeometryKind::POINT {
            if u.d == 4 && u.v == 4 && self.point_4ed_supports_ok(u) {
                return 4;
            }
            if u.d == 3 && u.v == 2 && self.two_equal_d_plus_one_resolvable(u) {
                return 27;
            }
        }
        self.within(g, u, with_stack)
    }

    /// The label WITHIN of the tree (`LABEL_120`): `resolvable_within_set`, then `resolvable_dangling` (0 for the
    /// modes other than 4 and 5), then `locally_resolvable`. Its first tests are [`Self::star_set_resolvable`] and
    /// [`Self::partial_star_resolvable`].
    fn within(&mut self, g: Id<GNode>, u: &mut ResolvingUtil, with_stack: bool) -> i32 {
        let r = self.resolvable_within_set(g, u, with_stack);
        if r != 0 {
            return r;
        }
        // `resolvable_dangling(alt, stack)` (0x9052a0), only if the caller gives no bonds (the argument a4).
        if !u.loaded {
            // Slot 28 (`idim_sys`): a split child is in no list of a partition.
            let p = self.idim_sys(g);
            let (code, stack) = self.resolvable_dangling(g, p);
            if with_stack && let Some(stack) = stack {
                u.out_stack = Some(stack);
            }
            if code != 0 {
                if u.alt.is_some() {
                    u.alt = Some(g);
                }
                return code;
            }
        }
        let pair = self.star_set_resolvable(g, u.alt.as_mut());
        if pair != 0 {
            return pair;
        }
        let partial = self.partial_star_resolvable(g, u.alt.as_mut());
        if partial != 0 {
            return partial;
        }
        self.locally_resolvable(g, u)
    }

    /// R(x) of the notes: slot 165, `resolvable(null, null, true, null)`. O(n).
    pub fn resolvable_code(&mut self, g: Id<GNode>) -> i32 {
        self.resolvable(g, true, false).0
    }

    /// The entry test of `DCM2_g_node::mark_resolved` (0x908ee0, decompiled lines 18 to 24): `true` (the level 0 with
    /// no slot 165) for the status 2, and for a member of a set (`my_set(false)`). O(1).
    ///
    /// The third case, `currently_regenerating` (0x795300) with no `all_fixed_shapes_resolved` (0x796550), needs an
    /// active dependence bond (the types 15 and 24) on the node, whose slot 147 the port does not read (task N.3).
    /// Measured with `gdb` in the COMSOL model 2231 (`re_evaluate` 13): a point with the status 2 of
    /// `DCM2_equal_size::mark_unresolvable` gives the level 0 in `empty_unknown_list` with no call of slot 165.
    fn mark_resolved_gives_0(&self, g: Id<GNode>) -> bool {
        self.g_status(g) == STATUS_2 || self.my_set(g).is_some()
    }

    /// `DCM2_g_node::mark_resolved(alt, want, prune)` (slot 178, 0x908ee0, notes section 104.2). The result is the
    /// level, and the stack of the bonds. O(n).
    ///
    /// For a plain g node with the code 0 and `prune`: the equal parameter pruner (`DCM2_equal_para_pruner::run(1)`,
    /// 0x46a700, decompiled lines 57 to 131) and a second call without `prune` (`equal_para_pruner_mark_resolved` of
    /// the module `equal_para_prune`).
    pub fn mark_resolved(&mut self, p: Id<Partition>, g: Id<GNode>, want: bool, prune: bool) -> i32 {
        // `DCM2_pgm_loop_hub_g_node::mark_resolved` (slot 178, 0x82bb60) gives 0.
        if self.g_nodes[g].pgm_hub.is_some() {
            return 0;
        }
        if self.curve_length_solve_d_node(g).is_some() {
            return self.curve_length_solve_mark_resolved(g);
        }
        // Measured with `gdb` in the API model of seed 7: `resolve_level` calls slot 178 of the relative transform
        // node, and `resolve_more` calls its slot 174 with `split_off_two_point` of the instance set.
        if self.g_nodes[g].relative_transform.is_some() {
            return self.relative_transform_mark_resolved(g);
        }
        if self.g_nodes[g].star.is_some() {
            // `DCM2_star_node::mark_resolved` (0x9ccdb0): 4 if slot 165 gives a result that is not 0.
            return self.star_resolvable(g);
        }
        if self.g_nodes[g].chain.is_some() {
            return self.chain_mark_resolved(g);
        }
        if self.is_equal_para(g) {
            return self.equal_para_mark_resolved(p, g);
        }
        if self.g_nodes[g].equal_size.is_some() {
            return self.equal_size_mark_resolved(g);
        }
        if self.g_nodes[g].pattern.is_some() {
            return self.pattern_mark_resolved(g);
        }
        if self.is_public_variable(g) {
            return self.public_variable_mark_resolved(g);
        }
        if self.is_radius_freedom(g) {
            return self.radius_freedom_mark_resolved(g);
        }
        if self.is_app_set(g) {
            return self.set_mark_resolved(g, prune);
        }
        assert!(
            self.g_nodes[g].variable.is_none(),
            "DCM2_variable_g_node::mark_resolved (0xb7c840) comes with task K.6c"
        );
        self.g_nodes[g].flags &= !S_INDEX_SET;
        if self.mark_resolved_gives_0(g) {
            return 0;
        }
        let (code, mut stack) = self.resolvable(g, want, true);
        self.g_nodes[g].flags &= !PRUNED;
        self.g_nodes[g].resolvable_type = code;
        if code != 0 {
            return self.determine_resolve_level(p, g, &mut stack, want);
        }
        if prune {
            return self.equal_para_pruner_mark_resolved(p, g, want, None).0;
        }
        0
    }

    /// `DCM2_g_node::mark_resolved(&alt, want, prune)` (slot 178, 0x908ee0) with an alt that is not null, as
    /// `resolvable_if_split` (0x903920) calls it. The result is the level. O(n).
    ///
    /// Slot 165 gets the alt ([`Self::resolvable_with`]): a member of a set can give the code 6 with the head of the set
    /// in the alt. Then `determine_resolve_level(alt, ...)` (0x908a00, decompiled lines 178 to 186): in the default
    /// case, the alt node gets the code (+288) and `resolve_level` runs on the alt node with the stack of the util.
    ///
    /// Measured in `x2_comsol_polygon` (step 538, abort 2650): the split child cn 29 in the set of the points cn 27 and
    /// cn 28 gives the code 6 and the level 1. Without the alt, the code is 0.
    ///
    /// # Panics
    ///
    /// For a node that is not a plain geometry node (a star, a chain, an equal size, a pattern node, or a variable),
    /// and for an alt that is not the node in a case of `determine_resolve_level` other than the default case: no
    /// scenario measured them (task B.5).
    pub fn mark_resolved_with_alt(&mut self, p: Id<Partition>, g: Id<GNode>, want: bool, prune: bool) -> i32 {
        self.mark_resolved_alt(p, g, want, prune).0
    }

    /// [`Self::mark_resolved_with_alt`] with the alt that slot 165 writes: the level and the alt node. A node with
    /// no alt of slot 165 (a radius freedom, the status 2, or the code 0) gives itself. O(n).
    ///
    /// # Panics
    ///
    /// As [`Self::mark_resolved_with_alt`].
    pub fn mark_resolved_alt(&mut self, p: Id<Partition>, g: Id<GNode>, want: bool, prune: bool) -> (i32, Id<GNode>) {
        if self.curve_length_solve_d_node(g).is_some() {
            // `DCM2_curve_length_solve_object::resolvable` (0x2f5470) writes the node into the alt.
            return (self.curve_length_solve_mark_resolved(g), g);
        }
        if self.is_radius_freedom(g) {
            return (self.radius_freedom_mark_resolved(g), g);
        }
        if self.is_app_set(g) {
            return (self.set_mark_resolved(g, prune), g);
        }
        if self.g_nodes[g].relative_transform.is_some() {
            // `DCM2_relative_transform_node::mark_resolved` (0x94ba00) writes the node itself into the alt.
            return (self.relative_transform_mark_resolved(g), g);
        }
        if self.g_nodes[g].value_node.is_some() {
            // `DCM2_value_g_node::mark_resolved` (0xb7b0f0): slot 165 (inline for the base function) gives the code
            // +288, and the result is 4 for a code that is not 0, else 0.
            let (code, out) = self.value_g_node_resolvable(g, true);
            self.g_nodes[g].resolvable_type = code;
            return (if code == 0 { 0 } else { 4 }, out);
        }
        assert!(
            self.g_nodes[g].t_node.is_none(),
            "DCM2_t_node::mark_resolved (0xaffbb0, slot 178 with stack_resolving_supports) has no port (task {})",
            super::t_nodes::TASK
        );
        let node = &self.g_nodes[g];
        assert!(
            node.star.is_none()
                && node.chain.is_none()
                && node.equal_size.is_none()
                && node.pattern.is_none()
                && node.variable.is_none()
                && !self.is_public_variable(g),
            "mark_resolved (slot 178) with an alt of a node that is not a plain g node comes with task B.5"
        );
        self.g_nodes[g].flags &= !S_INDEX_SET;
        if self.mark_resolved_gives_0(g) {
            return (0, g);
        }
        let (code, mut stack, alt) = self.resolvable_with(g, want, true, true);
        self.g_nodes[g].flags &= !PRUNED;
        self.g_nodes[g].resolvable_type = code;
        if code == 0 {
            if prune {
                return self.equal_para_pruner_mark_resolved(p, g, want, Some(alt));
            }
            return (0, alt);
        }
        if alt == g {
            return (self.determine_resolve_level(p, g, &mut stack, want), g);
        }
        // The rearrangement cases of `determine_resolve_level` do not read the alt: they compute the level of the node
        // itself (decompiled lines 82 to 129 of 0x908a00).
        if (7..=14).contains(&code) {
            return (self.determine_resolve_level(p, g, &mut stack, want), alt);
        }
        let kind = self.geometry(g).kind.0;
        let own_case =
            matches!(code, 0 | 2 | 3 | 5 | 7..=15 | 22..=26 | 30 | 31) || (code == 1 && (4..=6).contains(&kind));
        assert!(
            !own_case,
            "determine_resolve_level (0x908a00) of the code {code} with an alt that is not the node comes with task B.5"
        );
        self.process_active_bond_stack(&mut stack);
        self.g_nodes[alt].resolvable_type = code;
        (self.node_resolve_level(p, alt, &stack, want), alt)
    }

    /// `DCM2_g_node::determine_resolve_level(alt, stack, want, prune)` (0x908a00, notes section 104.1). O(n).
    ///
    /// The default case (the codes 4, 6, 16 to 21, 27 to 29, and more than 31, and the code 1 of a node that is not
    /// an ellipse or a parametric) first removes bonds from the stack ([`Self::process_active_bond_stack`]). The
    /// stack of the caller keeps that change, as the stack of the original.
    ///
    /// # Panics
    ///
    /// For the open paths of the circle rule of the code 2 (`circle_resolve_level`), the rearrangement codes 7, 12,
    /// 13, and 14 (task B.4), and for the panics of the local subdiagram of the codes 22 and 23
    /// ([`Self::local_subdiagram_level`]). The codes 10 and 11 use `ladder_resolved_set_resolve_level`.
    pub fn determine_resolve_level(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        stack: &mut Vec<Id<Bond>>,
        want: bool,
    ) -> i32 {
        let code = self.g_nodes[g].resolvable_type;
        let kind = self.geometry(g).kind.0;
        match code {
            0 => 0,
            1 if (4..=6).contains(&kind) => 1,
            3 | 15 | 24 | 25 | 26 => 1,
            5 | 30 => 2,
            31 => 5,
            2 => self.circle_resolve_level(g),
            8 | 9 => {
                let level = self.symmetric_pair_resolve_level(g);
                if want { level } else { i32::from(level != 0) }
            }
            10 | 11 => {
                let level = self.ladder_resolved_set_resolve_level(g);
                if want { level } else { i32::from(level != 0) }
            }
            // The port gives these codes only with the manager globals byte +19 ("use best code"), whose resolvable
            // tests stop first.
            7 => {
                let level = self.partial_star_resolve_level(g);
                if want { level } else { i32::from(level != 0) }
            }
            12 => {
                let level = self.rigid_star_rearrangement_resolve_level(g);
                if want { level } else { i32::from(level != 0) }
            }
            13 => not_in_slice("DCM2_g_node::find_offset_rearrangement_configuration", 0x90_6320, "B.4"),
            14 => not_in_slice("DCM2_g_node::rigid_dist_rearrangement_resolve_level", 0x91_b520, "B.4"),
            22 | 23 => self.local_subdiagram_level_want(g, code, want),
            _ => {
                self.process_active_bond_stack(stack);
                self.node_resolve_level(p, g, stack, want)
            }
        }
    }

    /// `process_active_bond_stack(stack)` (0x8ff1f0), which the default case of `determine_resolve_level` (0x908ab3)
    /// calls. The function removes each bond of the type 12 (`EQUAL_RADIUS`) from the stack. A bond of the type 46
    /// (`PARAMETER_VALUE`) stays only for an internal equal parameter value (`an_internal_equal_parameter_value`,
    /// 0x40caa0, the handler +288 is not null) or a `DCM2_var_para_d_node` (slot 78, `var_para_d_node`). The other
    /// bonds keep their sequence. O(b) in the bonds of the stack.
    pub fn process_active_bond_stack(&self, stack: &mut Vec<Id<Bond>>) {
        stack.retain(|&h| {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            match node.kind.0 {
                12 => false,
                46 => node.equal.is_some() || self.var_para_pnode(d).is_some(),
                _ => true,
            }
        });
    }

    /// `DCM2_equal_para::any_resolvable(g)` (slot 372, 0x469590) of the equal parameter `size`: `true` if the second
    /// end E (the g node of the second bond) of the d node of one of its first (active count) hes nodes, from the
    /// head, is not `g`, is not in a set (`my_set`), and has R(E) ≠ 0 ([`Self::resolvable_code`]). O(h·n).
    fn equal_para_any_resolvable(&mut self, size: Id<GNode>, g: Id<GNode>) -> bool {
        let es = self.equal_size(size);
        let hes: Vec<Id<DNode>> = es.hes.iter().take(es.active).copied().collect();
        hes.into_iter().any(|d| {
            let end = self.bonds[self.d_nodes[d].bonds[1]].g_node;
            end != g && self.my_set(end).is_none() && self.resolvable_code(end) != 0
        })
    }

    /// The equal-size test of the path k = 1 of `resolve_level` (0x9141f0, decompiled lines 621 thru 706) with the
    /// internal equal parameter values `values` (e > 0, in the sequence of their pushes onto the stack of the
    /// filter). A walk of that stack from its top puts each new equal size (slot 77) onto a second stack. Each equal
    /// size from the top of the second stack gets slot 372 ([`Self::equal_para_any_resolvable`]). A result `true`
    /// gives `true` (the level 3). O(e·h·n).
    fn equal_values_resolvable(&mut self, g: Id<GNode>, values: &[Id<DNode>]) -> bool {
        let mut sizes = Vec::new();
        for &d in values.iter().rev() {
            let size = self
                .equal_size_of_d(d)
                .expect("an internal equal parameter value has its equal size");
            if !sizes.contains(&size) {
                sizes.push(size);
            }
        }
        for size in sizes.into_iter().rev() {
            assert!(
                self.is_equal_para(size),
                "slot 372 of an equal size that is not an equal parameter in resolve_level (0x9141f0) comes with \
                 task B.3"
            );
            if self.equal_para_any_resolvable(size, g) {
                return true;
            }
        }
        false
    }

    /// The variable test of the path k = 1 of `resolve_level` (0x9141f0, decompiled lines 707 thru 720) with the
    /// `DCM2_var_para_d_node` bonds `vars` of the filter (v, in the sequence of their pushes onto the stack of the
    /// filter). The walk pops that stack: the first d node whose variable (+144 of its p node, slot 182) has an
    /// internal status other than 11 gives `true` (the level 3). O(v).
    ///
    /// # Panics
    ///
    /// If the p node of a d node of `vars` has no variable: the original reads +144 of a null pointer.
    fn var_para_resolvable(&self, vars: &[Id<DNode>]) -> bool {
        vars.iter().rev().any(|&d| {
            let p = self.var_para_pnode(d).expect("a d node of v is a DCM2_var_para_d_node");
            let variable = self.p_nodes.nodes[p]
                .variable
                .expect("the p node of a DCM2_var_para_d_node has its variable (+144)");
            self.g_status(variable) != 11
        })
    }

    /// `DCM2_g_node::support_resolvable(this, p)` (0x914070): for a plain partner, R(p) ≠ 0. A midpoint star
    /// changes p: refer to [`Self::star_support_resolvable`].
    fn support_resolvable(&mut self, g: Id<GNode>, partner: Id<GNode>) -> bool {
        self.star_support_resolvable(g, partner)
    }

    /// `DCM2_g_node::resolve_level(stack, want)` (0x9141f0, notes sections 112.2 and 114) for the slice. O(n).
    ///
    /// # Panics
    ///
    /// For the paths of the star types 40 to 42, 48, 64, and 65 (task B.4), the tangent and circle-centre tests of
    /// a circle (task G.7), and k ≥ 3 for a point or a circle (task K.5).
    ///
    /// The path k = 3 of a circle starts at 0x9152d0: refer to [`Self::circle_three_level`]. The path k = 3 of a
    /// point starts at 0x91489b: refer to [`Self::point_three_level`].
    pub(super) fn node_resolve_level(&mut self, p: Id<Partition>, g: Id<GNode>, stack: &[Id<Bond>], want: bool) -> i32 {
        // The filter, from the top of the stack: an internal equal parameter value (`an_internal_equal_parameter_value`,
        // 0x40caa0) goes onto the stack of e. A d node whose slot 78 (`var_para_d_node`) gives `true`, a
        // `DCM2_var_para_d_node`, goes onto the stack of v. A d node whose slot 79 (`a_pgm_loop_spoke_d_node`) gives
        // `true`, a PGM spoke, leaves the stack. The types 66 (with this node as `dependent`) and 71 leave the stack.
        let mut values = Vec::new();
        let mut vars = Vec::new();
        let mut ends = Vec::new();
        for &h in stack.iter().rev() {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if node.kind == ConstraintKind::PARAMETER_VALUE && node.equal.is_some() {
                values.push(d);
            } else if self.var_para_pnode(d).is_some() {
                vars.push(d);
            } else if !self.is_pgm_spoke(d) && !matches!(node.kind.0, 66 | 71) {
                ends.push(End {
                    d,
                    other: self.other_node(h),
                });
            }
        }
        let t = self.geometry(g).kind;
        match ends[..] {
            [] => 1,
            [e1] => self.level_one_bond(p, g, e1, (&values, &vars), want),
            [e1, e2] => self.level_two_bonds(p, g, (e1, e2), !values.is_empty() || !vars.is_empty(), want),
            _ if t == GeometryKind::LINE => self.level_line_many(g, &ends, want),
            [_, _, _, _] if t.0 != 3 && !is_circle(t) && t != GeometryKind::POINT => {
                let any = ends.iter().any(|e| self.resolvable_code(self.graph_node(e.other)) != 0);
                if any { 2 } else { 1 }
            }
            [e1, e2, e3] if t == GeometryKind::POINT => self.point_three_level(g, [e1, e2, e3], want),
            [e1, e2, e3] if is_circle(t) => self.circle_three_level(g, [e1, e2, e3], want),
            // 0x915d00: the ellipse goes to the step 3 of the path of a point (0x91497f).
            [e1, e2, e3] if t.0 == 3 => self.three_partners_level([e1, e2, e3], want),
            [_, _, _] => 0,
            [_, _, _, _] => {
                let any = ends.iter().any(|e| self.resolvable_code(self.graph_node(e.other)) != 0);
                if any || t.0 == 3 { 2 } else { 1 }
            }
            _ => 0,
        }
    }

    /// The path k = 1 of `resolve_level` (0x914a70 thru 0x915f33, notes section 114.2). `filtered` holds the internal
    /// equal parameter values (e) and the `DCM2_var_para_d_node` d nodes (v) of the filter.
    fn level_one_bond(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        e1: End,
        filtered: (&[Id<DNode>], &[Id<DNode>]),
        want: bool,
    ) -> i32 {
        let (values, vars) = filtered;
        let d1 = &self.d_nodes[e1.d];
        let (t1, flags1) = (d1.kind.0, d1.flags);
        if t1 == 55 {
            return 1;
        }
        let line = GeometryKind::LINE;
        if self.geometry(g).kind == line && self.geometry(e1.other).kind == line && !self.slot_204_angle(e1.d) {
            return 0;
        }
        if !want {
            return 1;
        }
        // h1 +80 and (h1 +64) +80 are null for the slice.
        let dof = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        if t1 == 78 && self.d_rows(e1.d) == dof {
            return 4;
        }
        let mode = self.partitions[p].mode;
        let gate = flags1 & D_IDENTITY == 0 || mode != 0 || self.g_nodes[g].flags & 0x20 != 0;
        // Decompiled line 578: the graph node of the partner (v234). Measured with `gdb` in the wide seed 16951: a
        // point with a DISTANCE to a control point in an internal rigid set gets the level 1, because the set is not
        // resolvable.
        if gate && self.support_resolvable(g, self.graph_node(e1.other)) {
            return 3;
        }
        if t1 == 64 {
            return 2;
        }
        // An offset node (slot 12 of the node data, `offset_node`), or a d node whose rows are not the freedoms of
        // `g`: for an offset node, R of the set of its base (`my_set` of slot 13, `offset_base`, else the base)
        // gives the level 3 if it is not 0 (decompiled lines 584 thru 612). Then the equal-size test of e and the
        // variable test of v give the level 3. Else the level is 1. Measured with `gdb` in the api session of the
        // seed 167: an offset of a fixed ellipse with one bond gets the level 1 (not 4) and goes to the level-0
        // list.
        let offset = self.g_nodes[g].offset_parent.is_some();
        if offset || self.d_rows(e1.d) != dof {
            if offset {
                let base = self.offset_root(g);
                let set = self.my_set(base).unwrap_or(base);
                if self.resolvable_code(set) != 0 {
                    return 3;
                }
            }
            let three =
                (!values.is_empty() && self.equal_values_resolvable(g, values)) || self.var_para_resolvable(vars);
            return if three { 3 } else { 1 };
        }
        match t1 {
            42 if self.pattern_star_of_d(e1.d).is_some() => self.level_pattern_star_partner(g, e1.d),
            40..=42 | 64 | 65 => self.level_star_partners(g, e1.d),
            _ => 4,
        }
    }

    /// The path k ≥ 3 of a line (0x915180, notes section 114.5, decompiled lines 1836 thru 1896).
    ///
    /// 1. An angle bond is a bond with slot 204 (`angle(false)`, [`Self::slot_204_angle`]), slot 303
    ///    ([`Self::active_angle_component`]), or the type 73. The rows minus the angle bonds more than 1 give 0.
    /// 2. Without `want`, the level is 1.
    /// 3. Each bond with no slot 204, from the top: a d node with a variable (slot 91) gives 2, and a partner whose
    ///    resolving bias comes after the bias of `g` gives 2.
    fn level_line_many(&mut self, g: Id<GNode>, ends: &[End], want: bool) -> i32 {
        let angles = ends
            .iter()
            .filter(|e| self.slot_204_angle(e.d) || self.active_angle_component(e.d) || self.d_nodes[e.d].kind.0 == 73)
            .count();
        let rows: i32 = ends.iter().map(|e| self.d_rows(e.d)).sum();
        if rows - i32::try_from(angles).unwrap_or(i32::MAX) > 1 {
            return 0;
        }
        if !want {
            return 1;
        }
        let tol = self.globals.resolutions.linear;
        for e in ends.iter().filter(|e| !self.slot_204_angle(e.d)) {
            if self.dimension_has_variable(e.d) {
                return 2;
            }
            let own = self.bias_of(g);
            let other = self.bias_of(e.other);
            if own.compare(&other, tol) < 0 {
                return 2;
            }
        }
        1
    }

    /// The star tests of the path k = 2 of `resolve_level` for a line (0x915919 thru 0x915d0d, decompiled lines 850
    /// thru 876). The result is `true` for the level 0. O(1).
    ///
    /// 1. Two d nodes of the types 40 or 41 (the type +236) with no active angle component (slot 303,
    ///    [`Self::active_angle_component`]) give 0.
    /// 2. With the effective types (slot 155) 42 and 0, in one of the two sequences, the d node of the type 42 with no
    ///    active angle component gives 0.
    /// 3. Each other pair goes to the general tests.
    fn line_star_level(&self, d1: Id<DNode>, d2: Id<DNode>) -> bool {
        let symmetry = |d: Id<DNode>| matches!(self.d_nodes[d].kind.0, 40 | 41);
        if symmetry(d1) && symmetry(d2) && !self.active_angle_component(d1) && !self.active_angle_component(d2) {
            return true;
        }
        match (self.d_effective_type(d1).0, self.d_effective_type(d2).0) {
            (42, 0) => !self.active_angle_component(d1),
            (0, 42) => !self.active_angle_component(d2),
            _ => false,
        }
    }

    /// The bond of an end: the bond of its d node whose pair is on the other end. O(1).
    fn end_bond(&self, e: End) -> Id<Bond> {
        let [b0, b1] = self.d_nodes[e.d].bonds;
        if self.other_node(b0) == e.other { b0 } else { b1 }
    }

    /// `level_0_tangent_supports(g, h1, h2)` (0x913810) of `resolve_level`: `true` if the two bonds of `g` hold
    /// COINCIDENT (6) or TANGENT (7) d nodes whose other ends are in type classes that a TANGENT joins. O(b) in the
    /// items of the class.
    ///
    /// 1. The two d nodes must have the types 6 or 7, and the identity class (+144) of the node of the two bonds must
    ///    be more than 0 and the same.
    /// 2. In the types table 0 (the global data +216 is 0 during the test): T1 and T2 are the type classes of the
    ///    pairs of the two bonds (`DCM2_h_node::type_class`, [`Self::bond_type_class`]), or for a bond with none,
    ///    slot 334 (`type_class(g_comp)`) of the node of the pair.
    /// 3. With T1 and T2, `DCM2_type_class::constrained(T2, TANGENT, false, false, true)` of T1
    ///    ([`Self::constrained_by`]) must give a bond. Then a point needs two COINCIDENT d nodes, and a line or a circle
    ///    (the types 1 and 2) two TANGENT d nodes. Each other type gives `false`.
    ///
    /// # Panics
    ///
    /// Where [`Self::constrained_by`] stops (an `offset_constrained` of a COINCIDENT item, task B.5).
    fn level_0_tangent_supports(&self, g: Id<GNode>, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let (k1, k2) = (
            self.d_nodes[self.bonds[h1].d_node].kind.0,
            self.d_nodes[self.bonds[h2].d_node].kind.0,
        );
        if !matches!(k1, 6 | 7) || !matches!(k2, 6 | 7) {
            return false;
        }
        let class = self.g_nodes[self.bonds[h1].g_node].identity_class;
        if class <= 0 || self.g_nodes[self.bonds[h2].g_node].identity_class != class {
            return false;
        }
        let type_class = |h: Id<Bond>| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            self.bond_type_class(pair, 0).or_else(|| {
                let other = self.bonds[pair].g_node;
                self.type_classes
                    .type_class(other, super::type_classes::GComp::of_kind(self.geometry(other).kind), 0)
            })
        };
        let (Some(t1), Some(t2)) = (type_class(h1), type_class(h2)) else {
            return false;
        };
        let constrained = self
            .constrained_by(t1, t2, 7)
            .unwrap_or_else(|cause| panic!("{cause} in level_0_tangent_supports (0x913810) comes with task B.5"));
        if constrained.is_none() {
            return false;
        }
        match self.geometry(g).kind.0 {
            0 => k1 == 6 && k2 == 6,
            1 | 2 => k1 == 7 && k2 == 7,
            _ => false,
        }
    }

    /// The axis classes of the path k = 2 of `resolve_level` for a point or a circle that is not a variable circle
    /// (decompiled lines 756 thru 783 and 926 thru 943, from 0x914d37). The result is `true` for the level 0. O(1).
    ///
    /// v60 and v59 are [`Self::star_axis_class`] of the d nodes of `e1` and `e2`. The level is 0 if:
    ///
    /// - v60 and v59 are not 0, and v60 is v59.
    /// - v60 is not 0, the other end of `e2` is a line, and v60 is its parallel class (+148).
    /// - v59 is not 0, the other end of `e1` is a line, and v59 is its parallel class.
    fn symmetric_axis_classes_level(&self, e1: End, e2: End) -> bool {
        let (v60, v59) = (self.star_axis_class(e1.d), self.star_axis_class(e2.d));
        let line_class = |g: Id<GNode>, class: i32| {
            self.geometry(g).kind == GeometryKind::LINE && self.g_nodes[g].classes[0] == class
        };
        (v60 != 0 && ((v59 != 0 && v60 == v59) || line_class(e2.other, v60))) || (v59 != 0 && line_class(e1.other, v59))
    }

    /// v60 (or v59) of `resolve_level` (decompiled lines 763 thru 782): for a d node of the type 40 whose star has no
    /// centre component (slot 304, `active_centre_component`, 0x9cb590), the negative of the parallel class (+148) of
    /// the axis (slot 287, `symmetry_axis`, which gives slot 281). Else 0. O(1).
    ///
    /// # Panics
    ///
    /// For a d node of the type 40 that is not a star d node of a rigid star.
    fn star_axis_class(&self, d: Id<DNode>) -> i32 {
        if self.d_nodes[d].kind.0 != 40 {
            return 0;
        }
        let star = self
            .star_of_d(d)
            .expect("a d node of the type 40 is a star d node (slot 279)");
        let rigid = self.g_nodes[star]
            .rigid_star
            .expect("a d node of the type 40 has a rigid star (slot 280)");
        if rigid.active_centre() {
            return 0;
        }
        self.g_nodes[self.star_third_node(star)].classes[0].wrapping_neg()
    }

    /// The resolving bias of a node from its working record (+520, its +16): `resolving_bias(n, null)` (0x5f60d0).
    #[must_use]
    pub fn bias_of(&self, g: Id<GNode>) -> crate::resolve::bias::ResolveBias {
        use crate::resolve::bias::{BiasKind, ResolveBias};
        self.g_nodes[g]
            .active_bias
            .map_or_else(ResolveBias::default, |(kind, weight)| ResolveBias {
                kind: BiasKind(kind),
                weight,
            })
    }

    /// The path k = 2 of `resolve_level` (0x914d2c and later, notes section 114.3) of the two ends `pair`. `values` is
    /// `true` if the filter found an internal equal parameter value or a `DCM2_var_para_d_node` (e or v more than 0).
    fn level_two_bonds(&mut self, p: Id<Partition>, g: Id<GNode>, pair: (End, End), values: bool, want: bool) -> i32 {
        let (e1, e2) = pair;
        let t = self.geometry(g).kind;
        let (g1, g2) = (e1.other, e2.other);
        if t == GeometryKind::LINE {
            if self.g_nodes[g].resolvable_type == 1 {
                return 1;
            }
            if self.equivalent(g1, g2) {
                if self.slot_204_angle(e1.d) == self.slot_204_angle(e2.d) {
                    return 0;
                }
            } else {
                self.assert_line_partners_not_in_one_class(g1, g2);
            }
            if self.line_star_level(e1.d, e2.d) {
                return 0;
            }
        } else if t == GeometryKind::POINT || is_circle(t) {
            let code = self.g_nodes[g].resolvable_type;
            // 0x915a3b thru 0x915a4c (the decompiled lines 918 to 925): a variable circle with the code 6 goes to CIRC
            // only if it is a variable radius set of its set bond type (+292). Else it goes to the star tests.
            let circ = is_circle(t)
                && self.a_variable_circle(g)
                && code != 1
                && (code != 6 || self.variable_radius_set(g, self.g_nodes[g].set_bond_type));
            if circ {
                if let Some(level) = self.circle_level(g, e1, e2) {
                    return level;
                }
            } else {
                if self.symmetric_axis_classes_level(e1, e2) {
                    return 0;
                }
                if self.equivalent(g1, g2) || self.identical_partners_level(e1, e2) {
                    return 0;
                }
            }
        }
        // GEN (0x914d58).
        if !want {
            return 1;
        }
        // 0x914d63 thru 0x914db1: a d node with a variable (`resolve_as_variable_dimension`, slot 91, whose base
        // function reads d +128) gives the level 2 (0x914cd0). Measured with `gdb` in `x2_comsol_fillet` (step 1135):
        // the point 58 with the DISTANCE 62 of the variable 64 asks no R of its partners.
        if self.dimension_has_variable(e1.d) || self.dimension_has_variable(e2.d) {
            return 2;
        }
        // 0x914db7 thru 0x914de2: an internal equal dimension (`an_internal_equal_dimension`, 0x40b6e0, d +288 is not
        // null), or e | v not 0, gives the level 2.
        if self.an_internal_equal_dimension(e1.d) || self.an_internal_equal_dimension(e2.d) || values {
            return 2;
        }
        // 0x914de8 thru 0x914e11 and 0x9168d1: a variable circle with the code 6 takes the path of a variable circle
        // set. A node that is not a variable circle goes back to 0x914e17 (measured: the point 6 of `l6_two_adds`, and
        // with `gdb` the centre point with the code 6 in `g7_comsol_arc`).
        if self.takes_variable_circle_set_path(g, self.partitions[p].mode) {
            return self.variable_circle_set_level(e1, e2);
        }
        // 0x9162cb jumps to 0x914cd0, which writes the level 2 and goes to the common end (0x91443f). Measured with
        // `gdb` in `x2_comsol_model1` (step 762): the dot product of the centre test is 0xbfe78e1960e6011f.
        if is_circle(t) && self.centre_test(g, e1, e2) {
            return 2;
        }
        let (et1, et2) = (self.d_effective_type(e1.d).0, self.d_effective_type(e2.d).0);
        if et1 | et2 != 0 {
            return self.level_divide(g, e1, e2, (et1, et2));
        }
        // 0x914e60 thru 0x914e80 and 0x916e6e: with the g2 globals byte +8 (correct s indices, the modes 4 and 5), two
        // tangent supports whose ends do not coincide (`DCM2_geometries_coincident(g1, g2, L, A)`) give the s index case
        // 4 and the level 1 (0x91696f).
        if self.globals.correct_s_indices_required
            && self.level_0_tangent_supports(g, self.end_bond(e1), self.end_bond(e2))
        {
            let globals = self.bond_globals();
            let r = &self.globals.resolutions;
            let coincident = super::effectively_fixed::geometries_coincident(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                r.linear,
                r.angular,
                &globals,
            );
            if !coincident {
                self.set_s_index_case(g, SIndexCase::LARGE);
                return 1;
            }
        }
        let (r, b) = self.find_bonds_between_rigid_supports(g, g, g1, g2);
        let kept = self.read_bonds_between_supports(&b);
        let first = kept.first().copied();
        for &d in &kept {
            if self.tangent_tests(g, d, e1, e2) {
                self.set_s_index_case(g, SIndexCase(4));
                return 1;
            }
        }
        let fixed = |s: &Self, n: Id<GNode>| s.g_nodes[n].fixed == FixedState::FIXED;
        let f_ok = first.is_some_and(|d| {
            let [h1, h2] = self.d_nodes[d].bonds;
            !self.a_variable_circle(self.bonds[h1].g_node) && !self.a_variable_circle(self.bonds[h2].g_node)
        });
        let r_ok = r && !self.a_variable_circle(g1) && !self.a_variable_circle(g2);
        if (fixed(self, g1) && fixed(self, g2)) || f_ok || r_ok {
            let ellipses = t == GeometryKind::POINT && self.geometry(g1).kind.0 == 3 && self.geometry(g2).kind.0 == 3;
            if ellipses
                || self.resolvable_code(self.graph_node(e1.other)) != 0
                || self.resolvable_code(self.graph_node(e2.other)) != 0
            {
                return 2;
            }
            return 1;
        }
        self.level_l443(g, e1, e2, !b.is_empty())
    }

    /// The d nodes B of `DCM2_find_bonds_between_rigid_supports` that the GEN path of `resolve_level` (0x9141f0) reads
    /// after the call at 0x914eda, in the read order. O(b) in B, plus the variable tests.
    ///
    /// The loop reads B from the top (0x914f01). It skips a d node with a variable (d +128, the test at 0x914f0c) and
    /// an internal equal dimension (`an_internal_equal_dimension` at 0x91680a). The first d node of the result is f
    /// (`cmovz` at 0x91681a), and only the d nodes of the result get the tangent tests.
    ///
    /// Measured with `gdb` in the generated model of the seed 2093 (the scenario `g1_internal_equal_support_bond`): in
    /// the first `empty_unknown_list` of the eighth solve, B of two lines with two COINCIDENT points has one d node, an
    /// internal equal DISTANCE. Thus f is null, and the level of each line is 3 (`level_l443`), not 2 and 1.
    pub(crate) fn read_bonds_between_supports(&self, b: &[Id<DNode>]) -> Vec<Id<DNode>> {
        b.iter()
            .rev()
            .copied()
            .filter(|&d| !self.dimension_has_variable(d) && !self.an_internal_equal_dimension(d))
            .collect()
    }

    /// The identity class test of LINE2 of `resolve_level` for a line with two partners that are not equivalent
    /// (0x915ae8 thru 0x915b46, notes section 114.3). If the test does not apply, the path goes on to the star tests
    /// (0x915919). O(1).
    ///
    /// If the identity class (+144) of g1 is more than 0 (a signed compare, `jle` at 0x915af5) and g2 has the same
    /// class, the two partners are at the same position. Then the level is 0 (the exit 0x91460a), unless g1 and g2 are
    /// each an alias parametric (`an_alias_parametric`, 0x591380, at 0x915b2f and 0x915b3f). A point and a line are not
    /// alias parametrics.
    ///
    /// From the disassembly. No scenario gets to 0x915b0f: the probe of `x2_comsol_polygon` with `gdb` sees no hit in
    /// the eleven `re_evaluate` calls, and the port tests pass with the two stops below.
    ///
    /// # Panics
    ///
    /// If the two partners have one identity class: the level 0 (0x915b36 and 0x915b46) and, for two alias parametric
    /// partners, the effective types and the `DCM2_dm_relax_parameter` test of the two bonds (0x915b4c thru 0x915c75)
    /// come with task B.4.
    fn assert_line_partners_not_in_one_class(&self, g1: Id<GNode>, g2: Id<GNode>) {
        let class = self.g_nodes[g1].identity_class;
        if class <= 0 || class != self.g_nodes[g2].identity_class {
            return;
        }
        if !self.an_alias_parametric(g1) || !self.an_alias_parametric(g2) {
            not_in_slice(
                "the level 0 of two partners of a line in one identity class in resolve_level",
                0x91_5b36,
                "B.4",
            );
        }
        not_in_slice(
            "the relax parameter test of two alias parametric partners of a line in one identity class in \
             resolve_level",
            0x91_5b4c,
            "B.4",
        )
    }

    /// DIV of `resolve_level` (0x9164ab, notes section 114.3): the supports with an effective type that is not 0.
    ///
    /// After `divide_support`, a circle (the types 2 and 12) with two point partners gets the level 4 if one bond is
    /// a CONCENTRIC and the other bond is a COINCIDENT whose partner is dragged directly (`being_dragged_directly(false)`,
    /// the decompiled lines 1287 to 1305). Measured with `gdb` in the third drag of the `wide` model of the seed 10342:
    /// the circle 12 with the CONCENTRIC point 11 and the COINCIDENT dragged point 4 gets the level 4, thus it goes to
    /// the immediate list and resolves first.
    fn level_divide(&mut self, g: Id<GNode>, e1: End, e2: End, et: (i32, i32)) -> i32 {
        if self.d_nodes[e1.d].kind.0 == 71 || self.d_nodes[e2.d].kind.0 == 71 {
            not_in_slice("get_resolve_level_supports", 0x91_64ab, "K.5");
        }
        // `divide_support` (0x913b10) gives (p, null) for a partner with no star (slot 130 is null).
        let (s1, t1) = self.divide_support(g, self.graph_node(e1.other));
        let (s2, t2) = self.divide_support(g, self.graph_node(e2.other));
        if self.dragged_coincident_with_concentric(g, e1, e2) {
            return 4;
        }
        let r = |s: &mut Self, n: Option<Id<GNode>>| n.is_some_and(|n| s.resolvable_code(n) != 0);
        if r(self, Some(s1)) || (s2 != s1 && r(self, Some(s2))) || r(self, t1) || r(self, t2) {
            // X keeps the value of want, which is true here.
            return self.level_l443(g, e1, e2, true);
        }
        if !((et.0 == 0 && et.1 == 48) || (et.1 == 0 && et.0 == 48)) {
            return 1;
        }
        self.level_type_48([Some(s1), Some(s2), t1, t2])
    }

    /// The CONCENTRIC and COINCIDENT test of DIV of `resolve_level` (0x9141f0, decompiled lines 1287 to 1305): `true`
    /// for a circle `g` (the types 2 and 12) whose two partners are points, if one bond is a CONCENTRIC and the other
    /// bond is a COINCIDENT whose partner is dragged directly. The original reads the two d node types in the order of
    /// the two ends, but the result does not change if the two ends change places. O(1).
    fn dragged_coincident_with_concentric(&self, g: Id<GNode>, e1: End, e2: End) -> bool {
        let point = |n: Id<GNode>| self.geometry(n).kind == GeometryKind::POINT;
        if !is_circle(self.geometry(g).kind) || !point(e1.other) || !point(e2.other) {
            return false;
        }
        let (k1, k2) = (self.d_nodes[e1.d].kind, self.d_nodes[e2.d].kind);
        let (concentric, coincident) = (ConstraintKind::CONCENTRIC, ConstraintKind::COINCIDENT);
        (k1 == concentric && k2 == coincident && self.being_dragged_directly(e2.other, false))
            || (k2 == concentric && k1 == coincident && self.being_dragged_directly(e1.other, false))
    }

    /// The test of a support of the type 48 in DIV of `resolve_level` (decompiled lines 1346 to 1392). O(1).
    ///
    /// The four supports are s1, s2, t1, and t2 of `divide_support`. If each support is unmovable (g node slot 94,
    /// `unmovable(null)`), the result is 1. Else, for a support that is not unmovable, the count of the other
    /// unmovable supports that it is constrained to must be more than 1. If it is not, the result is 2. If each
    /// count is more than 1, the result is 1.
    ///
    /// The count of a support a reads each other support b (not null, not a, and unmovable) in the sequence s1, s2, t1,
    /// t2, and adds 1 if `constrained_to(a, b, false)` (0x5e7860, [`Self::constrained_to_one_way`]) gives a d node
    /// (`cmp rax, 1` with `sbb` at 0x917174). O(s·(n + b) log n) in the four supports and their resolvable sets.
    pub(super) fn level_type_48(&self, supports: [Option<Id<GNode>>; 4]) -> i32 {
        let fixed = supports.map(|n| n.is_some_and(|n| self.unmovable(n)));
        if supports.iter().flatten().all(|&n| self.unmovable(n)) {
            return 1;
        }
        for (i, a) in supports.iter().enumerate() {
            let Some(a) = *a else { continue };
            if fixed[i] {
                continue;
            }
            let count = supports
                .iter()
                .zip(fixed)
                .filter(|&(b, f)| f && b.is_some_and(|b| b != a && self.constrained_to_one_way(a, b).is_some()))
                .count();
            if count <= 1 {
                return 2;
            }
        }
        1
    }

    /// L443 of `resolve_level` (0x91671b, notes section 114.3).
    fn level_l443(&self, g: Id<GNode>, e1: End, e2: End, x: bool) -> i32 {
        let line = GeometryKind::LINE;
        let t = self.geometry(g).kind;
        let (g1, g2) = (e1.other, e2.other);
        if self.geometry(g1).kind == line && self.geometry(g2).kind == line {
            if t != GeometryKind::POINT || x {
                return 3;
            }
            // With `DCM2_apply_transforms(state 0, flag 1)`: the cross product of the two directions (slot 52 with
            // (1, 1)). The state 0 reads the cached directions.
            let (u1, u2) = (self.cached_line_direction(g1), self.cached_line_direction(g2));
            let c = u1.x * u2.y - u1.y * u2.x;
            let angular = self.globals.resolutions.angular;
            // `comisd A, |c|` with `jbe` at 0x916bf2: A <= |c|, or a NaN, gives 3.
            if crate::branch::jbe(angular, c.abs()) {
                return 3;
            }
            // The decompiled lines 1427 and 1428: 0 if one of the two partners is dragged directly, else 2.
            let dragged = self.being_dragged_directly(g1, false) || self.being_dragged_directly(g2, false);
            return if dragged { 0 } else { 2 };
        }
        // 0x91673b and 0x916adb thru 0x916b25: a line with two COINCIDENT bonds whose own end nodes have the same
        // identity class (+144) that is more than 0 gives 3.
        if t == line && self.coincident_pair_in_class(e1, e2) {
            return 3;
        }
        if self.slot_204_angle(e1.d) {
            return 3;
        }
        2 + i32::from(self.slot_204_angle(e2.d))
    }

    /// The test of L443 at 0x916adb thru 0x916b25: `true` if d1 and d2 have the type 6 (COINCIDENT), and the own end
    /// nodes e1 and e2 of the two bonds (the node at +24 of the pointer at h +8, the owner of the bond list) have
    /// the same identity class (+144) that is more than 0. O(1).
    ///
    /// Measured with `gdb` in the steps 280 and 362 of `x2_comsol_polygon`: for the lines 14, 10, and 18 with two
    /// COINCIDENT bonds to points, e1 and e2 are the line itself, and its class is more than 0. Thus the level is 3.
    fn coincident_pair_in_class(&self, e1: End, e2: End) -> bool {
        let coincident = ConstraintKind::COINCIDENT;
        if self.d_nodes[e1.d].kind != coincident || self.d_nodes[e2.d].kind != coincident {
            return false;
        }
        let class = self.g_nodes[self.own_end(e1)].identity_class;
        class > 0 && class == self.g_nodes[self.own_end(e2)].identity_class
    }

    /// The own end node of a bond of the stack: the node at +24 of the pointer at h +8 (e1 of notes section 114.1),
    /// that is the g node of the bond of `e.d` whose partner is `e.other`. O(1).
    fn own_end(&self, e: End) -> Id<GNode> {
        let [h1, h2] = self.d_nodes[e.d].bonds;
        let own = if self.bonds[h1].g_node == e.other { h2 } else { h1 };
        self.bonds[own].g_node
    }

    /// The normalised direction of a line: slot 52 `line_direction(true, true)` in the apply-transforms state 0. The
    /// state 0 applies no rotation. O(k) in the copies of the geometry.
    ///
    /// A `DCM2_line` (0x5b9fc0) reads its cached direction (+440). A part child is a plain `DCM2_geometry` with no
    /// cache: `DCM2_geometry::line_direction` (0x5b99e0) calls `DCM_line_direction` of the application, thus the port
    /// records the read ([`Self::record_line_reads`]) and uses the last answer ([`Self::read_value`]).
    ///
    /// # Panics
    ///
    /// If the geometry is not a line with a cache or with the answers of the application.
    fn cached_line_direction(&self, g: Id<GNode>) -> d3u::geom::Vec2 {
        self.record_line_reads(g, &[super::no_cache::LineRead::Direction]);
        match self.read_value(g) {
            Some(crate::model::geometry::GeometryValue::Line { direction, .. }) => direction.normalised(),
            _ => panic!("the cross test of resolve_level needs two lines with a cache or with the answers of a part"),
        }
    }

    /// `stack_rigid_supports(g, F, S)` (0x922510, notes section 115.7): a depth-first walk over the rigid bonds.
    /// O(n) nodes.
    pub(super) fn stack_rigid_supports(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        out: &mut Vec<Id<GNode>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        out.push(g);
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return;
        }
        let ellipse = self.geometry(g).kind.0 == 3;
        for h in self.active_bonds(g) {
            let f = self.d_nodes[self.bonds[h].d_node].flags;
            let rigid = if ellipse {
                f & D_IDENTITY != 0 && f & D_RIGID != 0
            } else {
                f & D_RIGID != 0
            };
            if rigid {
                self.stack_rigid_supports(self.other_node(h), flagged, out);
            }
        }
    }

    /// `DCM2_find_bonds_between_rigid_supports(e1, e2, g1, g2, &B)` (0x923db0, notes section 115.4). The result is r
    /// and the d nodes B. O(n²) in the supports.
    ///
    /// A bond goes into B if its d node is not an angle (slot 204 with 0) and not a non-rigid bond
    /// (`DCM2_d_node::non_rigid_bond`, 0x40b3b0, [`Self::non_rigid_bond`]): thus an EQUAL_RADIUS does not go into B.
    /// Measured with `gdb` in the first `empty_unknown_list` of the generated COMSOL model of the seed 5201: for the
    /// point app#40 with a COINCIDENT to the circle app#1 and a DISTANCE to the point app#32, B is empty, although the
    /// circle app#1 has an EQUAL_RADIUS to the circle app#27, which is concentric with app#32. Thus f is null, and the
    /// level is 2 (`level_l443`), not 1.
    pub(crate) fn find_bonds_between_rigid_supports(
        &self,
        e1: Id<GNode>,
        e2: Id<GNode>,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> (bool, Vec<Id<DNode>>) {
        let (mut f1, mut f2) = (HashSet::from([e1]), HashSet::from([e2]));
        let (mut s1, mut s2) = (Vec::new(), Vec::new());
        self.stack_rigid_supports(g1, &mut f1, &mut s1);
        self.stack_rigid_supports(g2, &mut f2, &mut s2);
        f1.remove(&e1);
        f2.remove(&e2);
        // A circle with no internal constraint (`external_freedoms` 3, 0x5e68d0) keeps only the nodes of its identity
        // class (g +144).
        let variable = |n: Id<GNode>| {
            let node = &self.g_nodes[n];
            let external = i32::try_from(node.freedoms).map_or(0, |f| f - self.n_internal_constraints(n));
            self.geometries[node.geometry].kind.0 == 2 && external == 3
        };
        let in_class = |n: Id<GNode>, g: Id<GNode>| {
            let class = self.g_nodes[n].identity_class;
            class > 0 && class == self.g_nodes[g].identity_class
        };
        let (c1, c2) = (variable(g1), variable(g2));
        let mut any1 = false;
        let mut b = Vec::new();
        for &n in s1.iter().rev() {
            if c1 && !in_class(n, g1) {
                continue;
            }
            if self.g_nodes[n].fixed == FixedState::FIXED {
                any1 = true;
            }
            // 0x923fa0 thru 0x923fb8: with `correct_s_indices_required` the count is `node_count` of the bond list,
            // thus the walk includes the passive bonds.
            let p = self.partition_of(n);
            let bonds = if self.correct_s_indices(p) {
                nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[n].bonds)
            } else {
                self.active_bonds(n)
            };
            for h in bonds {
                let d = self.bonds[h].d_node;
                let m = self.other_node(h);
                if !self.d_angle(d) && !self.non_rigid_bond(d) && (!c2 || in_class(m, g2)) && f2.contains(&m) {
                    b.push(d);
                }
            }
        }
        let any2 = s2.iter().any(|&n| self.g_nodes[n].fixed == FixedState::FIXED);
        (any1 && any2, b)
    }

    /// `DCM2_idimension_system::resolve_level(n, flag)` (0x637bb0, notes section 32): `mark_resolved(null, true,
    /// true)` and the corrections. In the modes 1, 2, and 3, with no x2d behaviour and no first-order analysis, only
    /// the corrections of the singular mode (manager globals byte +251) apply. O(n).
    ///
    /// In the singular mode, a level that is not 0 gets `ensure_s_index_set` ([`Self::set_s_index`] if the bit
    /// 0x20000000 of +488 is clear). Then a low s index ([`SIndex::low`]) marks the node with the flag of
    /// `resolve_more` and gives 0. In the singular mode, in the localised modes 4 and 5, and with `solving_for_foa`
    /// ([`Self::solving_for_foa`]), a singular s index (`singular_s_index`, 0x9021d0: the angular resolution, or 1e-8
    /// with `solving_for_foa`) or the case 0 gives 0. Then in the modes 4 and 5, the level 4 becomes 2, and an s index
    /// that `bad_but_allowed_threshold_localised_solve` (0x96e220, [`SIndex::bad_but_allowed`]) gives gives 5.
    ///
    /// The partition object +3280 is null in the port. After the test of the singular mode, `x2d_operation` (option
    /// 1038100, or the object +3280) or the mode 5 gives `ensure_s_index_set`, and a node that is
    /// `singular_but_computable` (0x901f70) gives 2.
    ///
    /// Measured with `gdb` in the `feat` model of the seed 2645 (size 12, option 1038100): `resolve_level` calls
    /// `ensure_s_index_set` of a point with two COINCIDENT bonds to lines (one read of the direction of a part child),
    /// and `resolve_best_level_1` then calls `set_s_index` again (a second read).
    ///
    /// # Panics
    ///
    /// For the panics of `singular_but_computable` (the identities of the drag, task K.5).
    pub fn partition_resolve_level(&mut self, p: Id<Partition>, g: Id<GNode>) -> i32 {
        let level = self.mark_resolved(p, g, true, true);
        // Slot 19 (`reset_flag`) of the node: the bit of the flag of `resolve_more` goes.
        self.partitions[p].plan.resolve_flag.remove(&g);
        if level == 0 {
            return 0;
        }
        let singular = self.globals.singular_mode;
        if singular {
            self.ensure_s_index_set(g);
            if self.node_s_index(g).low() {
                // Slot 18 (`set_flag`): the bit, and slot 2 of the flag adds the node to its list.
                self.partitions[p].plan.resolve_flag.insert(g);
                return 0;
            }
        }
        let mode = self.partitions[p].mode;
        if self.globals.options.flag(crate::options::keys::X2D_BEHAVIOUR) || mode == 5 {
            self.ensure_s_index_set(g);
            if self.foa_singular_but_computable(g) {
                return 2;
            }
        }
        let localised = matches!(mode, 4 | 5);
        let foa = self.solving_for_foa(p);
        if singular || localised || foa {
            self.ensure_s_index_set(g);
            let s = self.node_s_index(g);
            // `singular_s_index` (0x9021d0): `DCM2_s_index_data::singular` with `solving_for_foa`.
            if s.singular(self.globals.resolutions.angular, foa) || s.case == SIndexCase::NOT_RESOLVABLE {
                return 0;
            }
        }
        if level == 4 {
            return if localised { 2 } else { 4 };
        }
        if localised {
            self.ensure_s_index_set(g);
            if self.node_s_index(g).bad_but_allowed() {
                return 5;
            }
        }
        level
    }

    /// `DCM2_g_node::ensure_s_index_set()` (0x904bb0): [`Self::set_s_index`] if the bit 0x20000000 of +488 is clear.
    /// The result is `true`. O(1), plus the s index.
    pub fn ensure_s_index_set(&mut self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].flags & S_INDEX_SET == 0 {
            self.set_s_index(g);
        }
        true
    }

    /// The s index data of a node (+256). O(1).
    #[must_use]
    pub fn node_s_index(&self, g: Id<GNode>) -> SIndex {
        let node = &self.g_nodes[g];
        SIndex {
            value: node.s_index,
            case: node.s_index_case,
        }
    }
}

/// The node resolve and the s index.
impl<F: Application> System<F> {
    /// `DCM2_g_node::resolve(R, U, D)` (slot 174, 0x90f230, notes section 108.1). The result is `true` if the node
    /// resolves. O(n) in the bonds of the node and of its partners.
    ///
    /// # Panics
    ///
    /// For the codes of the special resolves that the slice does not reach: the split of an ellipse (task B.3) and the
    /// rearrangements (task B.4). The code 1 calls [`Self::split_angular`] for a line and the types 4 to 6 and
    /// [`Self::split_position`] (with `make`) for a circle (the types 2 and 12), and the code 2 calls
    /// [`Self::split_radius`], with the system dimension list (+144) of `p` as D. Then the plain path follows. The
    /// code 9 is [`Self::position_only_symmetric_pair_resolve`].
    pub fn resolve_node(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        // Slot 174 of a hub (0x83cc20) writes +576 and then calls this base function.
        if self.g_nodes[g].pgm_hub.as_deref().is_some_and(|data| !data.resolved) {
            return self.hub_resolve(p, g, unknown);
        }
        if self.g_nodes[g].relative_transform.is_some() {
            return self.relative_transform_resolve(p, g, unknown);
        }
        if self.g_nodes[g].chain.is_some() {
            return self.chain_resolve(p, g, unknown);
        }
        if self.curve_length_solve_d_node(g).is_some() {
            // Slot 174 of a curve length solve object is its own function (0x2f38f0).
            return self.curve_length_solve_resolve(p, g, unknown);
        }
        if self.g_nodes[g].variable.is_some() {
            return self.variable_resolve(p, g, unknown);
        }
        if self.is_public_variable(g) {
            return self.public_variable_resolve(p, g, unknown);
        }
        if self.is_radius_freedom(g) {
            return self.radius_freedom_resolve(p, g, unknown);
        }
        if self.is_app_set(g) {
            return self.set_resolve(p, g, unknown);
        }
        if self.g_nodes[g].flags & PRUNED != 0 {
            not_in_slice("DCM2_equal_para_pruner::run(0)", 0x90_f230, "K.5");
        }
        let old = self.g_nodes[g].resolvable_type;
        let (code, mut stack) = self.resolvable(g, true, true); // Slot 174 of a symmetry star (0xae23e0) and of a pattern star (0x7a5990) is `resolve_common` and
        // `move_supports`, with the result `true` and no resolvable test. The other stars use this function.
        let own = self.g_nodes[g].star.as_ref().map(|data| data.kind);
        assert!(
            code != 0
                || !matches!(
                    own,
                    Some(super::star::StarKind::Symmetry | super::star::StarKind::Pattern)
                ),
            "DCM2_symmetry_star::resolve (0xae23e0) and DCM2_pattern_star::resolve (0x7a5990) of a star with an \
             active bond come with task B.4"
        );
        self.g_nodes[g].resolvable_type = code;
        if code == 0 {
            return false;
        }
        if code != old && self.determine_resolve_level(p, g, &mut stack, true) == 0 {
            self.g_nodes[g].resolvable_type = old;
            if self.determine_resolve_level(p, g, &mut stack, true) == 0 {
                return false;
            }
        }
        if self.g_nodes[g].flags & DANGLING != 0 {
            return self.dangling_resolve(p, g, unknown);
        }
        match self.g_nodes[g].resolvable_type {
            1 => match self.geometry(g).kind.0 {
                1 | 4..=6 => {
                    self.split_angular(p, g, unknown);
                }
                2 | 12 => {
                    let list = self.partitions[p].system_dimensions;
                    self.split_position(p, g, unknown, list, true);
                }
                _ => {}
            },
            2 => {
                self.split_radius(p, g, unknown);
            }
            // The resolve is 0x90f230. Its split of an ellipse is `split_ellipse` (0x902b90).
            3 => not_in_slice("DCM2_g_node::split_ellipse", 0x90_2b90, "B.3"),
            // `resolve_set(R, U, &stack)` makes a `DCM2_resolved_set` at the head of R, and its result is the result.
            6 => return self.resolve_set(p, g, &stack, unknown),
            8 => return self.symmetric_pair_resolve(p, g, unknown),
            9 => return self.position_only_symmetric_pair_resolve(p, g, unknown),
            10 | 11 => return self.ladder_resolved_set_resolve(p, g, unknown),
            23 => return self.locally_numerical_resolve(p, g, unknown),
            7 => return self.resolve_partial_star_rearrangement(p, g, unknown),
            12 => return self.resolve_rigid_star_rearrangement(p, g, unknown),
            5 => return self.equally_local_pair_resolve(p, g, unknown),
            code @ (13..=15 | 22 | 25 | 26 | 30 | 31) => {
                panic!("the special resolve {code} of DCM2_g_node::resolve (0x90f230) comes with task B.4")
            }
            _ => {}
        }
        self.plain_resolve(p, g, unknown, &stack)
    }

    /// The plain path of `resolve` (notes section 108.1), with the stack of `resolvable`. O(n) in the bonds.
    ///
    /// After `DCM2_roots::calculate(&keep)` (0x90f417): a root construction that wrote `keep` false (for example
    /// `root_from_one` before `DCM2_r_p_pa`, or `DCM2_r_2d`) clears the undo flags of the stack
    /// ([`Self::clear_undo_for_dynamic`]). Then `resolve_coupled_equal_distances` (0x90f49e) runs on the stack.
    fn plain_resolve(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
        stack: &[Id<Bond>],
    ) -> bool {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let mut keep = true;
        let ok = self.calculate_roots_keep(g, 0, Some(&mut keep));
        self.globals.apply_state = saved;
        if !ok {
            return false;
        }
        if !keep {
            self.clear_undo_for_dynamic(stack);
        }
        self.resolve_coupled_equal_distances_in(p, stack, unknown);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[g].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.set_node_status(g, RESOLVED);
        // `remove_depth` (0x35bf70) acts only on a node with a depth (+448) more than 0: none in the slice.
        self.passify_all_active(g);
        self.resolve_internal(g);
        // The loop 0x90f514 to 0x90f55f walks each bond of the list +168 from the head, active or passive: thus a d
        // node between two fixed geometries, with a passive bond, also gets the status 11.
        let bonds = self.g_nodes[g].bonds;
        for h in nodes_of(&self.bonds, &self.bond_lists, bonds) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_FLAG_2 != 0 {
                self.set_d_status(d, RESOLVED);
            }
        }
        self.move_supports(p, g, unknown);
        true
    }

    /// `DCM2_g_node::passify_all_active()` (slot 181, 0x904990). O(n) in the bonds.
    ///
    /// A fixed or frozen node, or a node in a fixed set (`my_set` with +140 equal to 0), with more than one active
    /// bond gets `rearrange_between_fixed` first (the call at 0x904a73, `System::rearrange_between_fixed`). Then each
    /// active bond of the node,
    /// from the head: its d node gets the status 11. `valid_within_scalable_set`
    /// (slot 264) is false in the slice, thus the pair bond (h +64) in the list of the partner becomes passive.
    /// `free_subgraph` (slot 61, 0x400cc0) does nothing without a variable (d +128). For a star d node it is
    /// [`Self::star_free_subgraph`] (0x9cad50). The bonds of the node keep
    /// their state.
    ///
    /// # Panics
    ///
    /// Where `rearrange_between_fixed` panics.
    pub fn passify_all_active(&mut self, g: Id<GNode>) {
        let fixed_set = self.my_set(g).is_some_and(|s| self.g_nodes[s].fixed.0 == 0);
        if (self.g_nodes[g].fixed.0 <= 1 || fixed_set) && self.g_nodes[g].bond_counts.0[0] > 1 {
            self.rearrange_between_fixed(g);
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            if let Some(pair) = self.bonds[h].pair {
                self.passify_bond(pair);
            }
            self.d_free_subgraph(d);
        }
    }

    /// Slot 61 of the d node `d` (`free_subgraph()`): the implementations of the d node classes that the port has.
    /// O(r) in the ring of a renormalised d node, plus the star and the equal size.
    ///
    /// - A star d node (0x9cad50) frees the star ([`Self::star_free_subgraph`]).
    /// - An internal distance or an internal equal parameter value (0x400cc0, the helper object +288 is not null)
    ///   calls `equal_d_resolved` of its equal size (slot 77, [`Self::equal_d_resolved`]). Measured with `gdb` in
    ///   `wide_19533_30`: `passify_all_active` of the resolve of a geometry calls it for a PARAMETER_VALUE.
    /// - A d node with a public variable (0x400cc0) makes the cf node of the variable passive
    ///   (`free_subgraph_variable`). The internal d node of a chain does the same with the cf node of the chain
    ///   variable (`free_subgraph_chain_variable`).
    /// - A renormalised d node (0x3fe470) clears its byte +320 and can prune its partner
    ///   ([`Self::renormalised_free_subgraph`]).
    ///
    /// Each other d node does nothing (`DCM2_d_node::free_subgraph` with no variable).
    pub fn d_free_subgraph(&mut self, d: Id<DNode>) {
        if let Some(star) = self.star_of_d(d) {
            self.star_free_subgraph(star);
        }
        let node = &self.d_nodes[d];
        let equal_value = node.kind == ConstraintKind::PARAMETER_VALUE && node.equal.is_some();
        if self.an_internal_equal_distance(d) || equal_value {
            self.equal_d_resolved(d);
        }
        self.free_subgraph_variable(d);
        self.free_subgraph_chain_variable(d);
        if self.split_nodes.renormalised.contains_key(&d) {
            self.renormalised_free_subgraph(d);
        }
    }

    /// `DCM2_g_node_data::move_supports(U)` (slot 6 of the node data, 0x90e690, notes section 115.8). O(n) in the
    /// bonds, with a `resolvable` call for each.
    ///
    /// Part A: if the list of the radius bonds (+176) has an active bond, slot 63 (`move_dependent`,
    /// [`Self::r_move_dependent`]) of the r node of each of the first n radius bonds from the head, with n the active
    /// count at the start (0x90eb30 thru 0x90eb5a). The list is the list of the g node of the node data (its +8),
    /// which is the node itself. For each active bond of the node (the count is read again after each bond): a bond
    /// with the bit 2 at d +296 counts but does nothing. `move_dependent` (slot 63) does nothing without a variable,
    /// and for a star d node it is [`Self::star_move_dependent`] (0x9cada0). Then the partner (the graph node of the
    /// pair bond: the set of a set member) moves to U if it is resolvable now, and a concentric point of a circle
    /// partner can follow it (`move_concentric_point`). Then, if the partner is an offset node or has offsets and does
    /// not have the flag of the walk, the base of its offset tree goes to
    /// [`Self::move_now_resolvable_tree_to_unknown_list`] (the set of the base to slot 177), and the partner gets the
    /// flag (0x90e7e0 thru 0x90e8a0). Measured with `gdb` in the api session of the seed 587: `resolve` (0x90f571)
    /// calls this function, which calls the tree walk (0x90ea33) 38 times with the base ellipse (type 3) of the offset
    /// ellipse. Without the walk, the offset ellipse resolved after the circle 21, which then got the code 23 in place
    /// of 4 (the api seeds 400 and 587).
    ///
    /// At the end, a parametric curve (the types 4 to 6) that is not a regenerated parametric gives its original
    /// (slot 62) to [`Self::move_regenerated_parametric`]. Measured with `gdb` in the CAD model of the seed 6870: the
    /// resolve of the split spline app#17 moves its split child back to U, and the child then resolves with the code
    /// 24.
    pub(crate) fn move_supports(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if self.g_nodes[g].offset_parent.is_some() {
            self.offset_move_supports(p, g, unknown);
            return;
        }
        if let Some(radius_list) = self.g_nodes[g].radius_bonds
            && self.g_nodes[g].radius_bond_counts.0[0] > 0
        {
            let n = self.g_nodes[g].radius_bond_counts.0[0];
            let mut next = self.radius_bond_lists[radius_list].head();
            for _ in 0..n {
                let Some(h) = next else { break };
                next = self.radius_bonds[h].links.next();
                let r = self.radius_bonds[h].r_node;
                self.r_move_dependent(p, r, unknown);
            }
        }
        let list = self.g_nodes[g].bonds;
        let mut h = self.bond_lists[list].head();
        let mut i = 0;
        let mut n = self.g_nodes[g].bond_counts.0[0];
        // The partners with the `DCM2_flag` of the walk (the flag controller +140 of the global data). The function
        // clears the flags at its end, thus a local list is equivalent.
        let mut flagged: Vec<Id<GNode>> = Vec::new();
        while i < n {
            let Some(cur) = h else { break };
            h = self.bonds[cur].links.next();
            let d = self.bonds[cur].d_node;
            if self.d_nodes[d].flags & D_FLAG_2 != 0 {
                i += 1;
                continue;
            }
            // A PARAMETER_VALUE gets slot 63 only with a helper object (+288) or a variable (+128), and its partner
            // does not move.
            if self.d_nodes[d].kind.0 == 46 {
                if self.an_internal_equal_dimension(d) || self.dimension_has_variable(d) {
                    self.d_move_dependent(p, d, unknown);
                }
                n = self.g_nodes[g].bond_counts.0[0];
                i += 1;
                continue;
            }
            self.d_move_dependent(p, d, unknown);
            // `DCM2_h_node::graph_node` (0x61db60) of the pair bond: the set of a member, or the g node.
            let other = self.other_node(cur);
            let partner = self.my_set(other).unwrap_or(other);
            if self.move_now_resolvable_to_unknown_list(p, partner, unknown).is_some() {
                self.move_concentric_point(p, partner, unknown);
            }
            // A partner that is an offset node (slot 12 of its node data) or that has offsets, and that does not have
            // the flag: the base of its offset tree (slot 13), or the set of the base, moves with its tree.
            let offset_partner =
                self.g_nodes[partner].offset_parent.is_some() || !self.g_nodes[partner].offsets.is_empty();
            if offset_partner && !flagged.contains(&partner) {
                let base = self.offset_root(partner);
                if let Some(set) = self.my_set(base) {
                    self.move_now_resolvable_to_unknown_list(p, set, unknown);
                } else {
                    self.move_now_resolvable_tree_to_unknown_list(p, base, unknown);
                }
                flagged.push(partner);
            }
            n = self.g_nodes[g].bond_counts.0[0];
            i += 1;
        }
        // The tail of 0x90e690: a parametric curve (the types 4 to 6) that is not a regenerated parametric gives its
        // original (slot 62) to `move_regenerated_parametric(unknown)`.
        if (4..=6).contains(&self.geometry(g).kind.0) && !self.a_regenerated_parametric(g, false) {
            let original = self.split_original(g);
            self.move_regenerated_parametric(original, unknown);
        }
    }

    /// Slot 6 of the node data of an offset node: `DCM2_offset_g_node_data::move_supports(U)` (0x769f20). O(n) in the
    /// bonds, with a `resolvable` call for each.
    ///
    /// For each active bond of the node, from the head (the count is read again after each bond): a bond with the bit
    /// 2 at d +296 counts but does nothing. A d node of the type 46 gets slot 63 (`move_dependent`) only if it is an
    /// internal equal dimension. Each other d node gets slot 63, and then the partner (`DCM2_h_node::graph_node` of the
    /// other bond) gets slot 177 ([`Self::move_now_resolvable_to_unknown_list`]). At the end, the base of the offset
    /// tree (slot 13 of the node data of the parent, `offset_base`), or its set, gets slot 177. The radius bonds and
    /// the concentric point of the base function do not occur.
    fn offset_move_supports(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        let list = self.g_nodes[g].bonds;
        let mut h = self.bond_lists[list].head();
        let mut i = 0;
        let mut n = self.g_nodes[g].bond_counts.0[0];
        while i < n {
            let Some(cur) = h else { break };
            h = self.bonds[cur].links.next();
            let d = self.bonds[cur].d_node;
            if self.d_nodes[d].flags & D_FLAG_2 == 0 {
                if self.d_nodes[d].kind.0 == 46 {
                    if self.an_internal_equal_dimension(d) {
                        self.d_move_dependent(p, d, unknown);
                    }
                } else {
                    self.d_move_dependent(p, d, unknown);
                    let partner = self.graph_node(self.other_node(cur));
                    self.move_now_resolvable_to_unknown_list(p, partner, unknown);
                }
                n = self.g_nodes[g].bond_counts.0[0];
            }
            i += 1;
        }
        let base = self.offset_root(g);
        let target = self.my_set(base).unwrap_or(base);
        self.move_now_resolvable_to_unknown_list(p, target, unknown);
    }

    /// Slot 63 of the d node `d` (`move_dependent(U)`): the implementations of the d node classes that the port has.
    /// O(n) in the nodes that the slot moves, with a `resolvable` call for each.
    ///
    /// - A star d node (0x9cada0) resolves the star and moves its ends ([`Self::star_move_dependent`]).
    /// - An internal distance or an internal equal parameter value (0x400c20, the helper object +288 is not null)
    ///   calls slot 369 (`move_equal_v_dependent`) of its equal size ([`Self::move_equal_v_dependent`]). Slot 369
    ///   of `DCM2_equal_para` is the base function 0x489450.
    /// - A d node with a public variable (0x400c20) moves the variable (`move_dependent_variable`).
    /// - A renormalised d node (0x3fe920) moves the ends of the last active member of its ring
    ///   ([`Self::renormalised_move_dependent`]).
    ///
    /// Each other d node does nothing (`DCM2_d_node::move_dependent` with no variable).
    pub fn d_move_dependent(&mut self, p: Id<Partition>, d: Id<DNode>, unknown: Id<NodeList<GNode>>) {
        if let Some(star) = self.star_of_d(d) {
            self.star_move_dependent(p, star, unknown);
        }
        let node = &self.d_nodes[d];
        let equal_value = node.kind == ConstraintKind::PARAMETER_VALUE && node.equal.is_some();
        if self.an_internal_equal_distance(d) || equal_value {
            self.move_equal_v_dependent(p, d, unknown);
        }
        self.move_dependent_variable(p, d, unknown);
        if self.split_nodes.renormalised.contains_key(&d) {
            self.renormalised_move_dependent(p, d, unknown);
        }
    }

    /// `DCM2_g_node::move_now_resolvable_to_unknown_list(p, U)` (slot 177, 0x909200, notes section 115.8). O(n).
    pub fn move_now_resolvable_to_unknown_list(
        &mut self,
        p: Id<Partition>,
        node: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> Option<Id<GNode>> {
        // `DCM2_pgm_loop_hub_g_node::move_now_resolvable_to_unknown_list` (slot 177, 0x82bb70) gives 0.
        // `DCM2_s_node::resolved` (0x9d6ff0): the statuses 6 thru 15.
        if self.g_nodes[node].pgm_hub.is_some() || self.g_resolved(node) {
            return None;
        }
        // The alt is the node itself, the head of a set for the code 6, or the end of a chain of a ladder.
        let (code, _, alt) = self.resolvable_with(node, true, false, true);
        if code == 0 {
            // Each chain of +248 that is not `RESOLVED` goes to U (slot 202) and loses bit 29 of +488 (decompiled
            // lines 76 to 95).
            for c in self.g_nodes[node].chains.clone() {
                if self.g_status(c) != RESOLVED {
                    self.move_to_unknown_list(p, c, unknown);
                    self.g_nodes[c].flags &= !S_INDEX_SET;
                }
            }
            self.move_now_resolvable_through_bonds(p, node, unknown);
            self.move_now_resolvable_dependents(p, node, unknown);
            return None;
        }
        self.move_to_unknown_list(p, alt, unknown);
        self.g_nodes[alt].flags &= !S_INDEX_SET;
        // In a localised mode, the alternative resolve of the node also goes to U (decompiled lines 52 thru 64).
        // Measured with `gdb` in the ineq session 759: after the resolve of the point app#3, `move_supports` moves the
        // point app#2 and then the circle app#8 (0x9095c8), the alternative resolve of app#2. Thus the circle resolves
        // before the point app#7.
        if matches!(self.partitions[p].mode, 4 | 5)
            && let Some(other) = self.find_alternative_resolve(p, node)
        {
            self.move_to_unknown_list(p, other, unknown);
            self.g_nodes[other].flags &= !S_INDEX_SET;
        }
        self.move_now_resolvable_dependents(p, node, unknown);
        Some(alt)
    }

    /// `DCM2_g_node::move_now_resolvable_tree_to_unknown_list(U)` (0x903850) of the node `g` of an offset tree. O(n) in
    /// the tree, with a `resolvable` call for each node.
    ///
    /// First each offset of the offset list (+192, from its head: the newest offset first) that is not resolved
    /// (`DCM2_s_node::resolved`, the statuses 6 thru 15) gives its graph node (the set of a set member) to this
    /// function. Then, if `g` does not have the status 11 and is not in U, the graph node of `g` gets slot 177
    /// ([`Self::move_now_resolvable_to_unknown_list`]).
    pub fn move_now_resolvable_tree_to_unknown_list(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) {
        for o in self.g_nodes[g].offsets.clone().into_iter().rev() {
            if !self.g_resolved(o) {
                let node = self.graph_node(o);
                self.move_now_resolvable_tree_to_unknown_list(p, node, unknown);
            }
        }
        if self.g_status(g) != RESOLVED && self.g_nodes[g].links.list() != Some(unknown) {
            let node = self.graph_node(g);
            self.move_now_resolvable_to_unknown_list(p, node, unknown);
        }
    }

    /// `LABEL_5` of `move_now_resolvable_to_unknown_list` (0x909200, decompiled lines 139 thru 176): with
    /// `use_t_nodes`, the dependents of `node` (`stack_dependents`, 0x796ac0) from the top of the stack. Each
    /// dependent that is not in U and not in `resolved_list` (+72) goes to U (slot 202) and loses bit 29 of +488 if
    /// `locally_numerical_resolvable(0)` (0x909090) is not 0. O(d) in the dependents, plus their resolvable tests.
    fn move_now_resolvable_dependents(&mut self, p: Id<Partition>, node: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if !self.use_t_nodes(p) {
            return;
        }
        let resolved = self.partitions[p].resolved;
        for dependent in self.stack_dependents(node).into_iter().rev() {
            let list = self.g_nodes[dependent].links.list();
            if list == Some(unknown) || list == Some(resolved) {
                continue;
            }
            if self.locally_numerical_resolvable(dependent, 0) != 0 {
                self.move_to_unknown_list(p, dependent, unknown);
                self.g_nodes[dependent].flags &= !S_INDEX_SET;
            }
        }
    }

    /// `DCM2_g_node::stack_dependents(stack)` (0x796ac0) of `g`: the g nodes that depend on `g`, in the sequence of the
    /// pushes (the original reads the stack from the last push). O(i) in the bond items of the type class of `g`.
    ///
    /// With the gate of the type classes ([`Self::use_type_classes`]) and a type class C of `g`
    /// (`DCM2_g_node::type_class`, 0xb39120): for each bond item of C (the list +104, from the head), D is the d node
    /// of its bond. If D is a DEPENDENCE (15) or a SIMPLE_DEPENDENCE (24), its two bonds (+120 and its pair +64) are
    /// active (+52 is 0), and the second bond is on the g node of the item, then the g node of the first bond goes onto
    /// the stack one time (a `DCM2_flagged_nodes` set).
    pub(in crate::system) fn stack_dependents(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        if !self.use_type_classes() {
            return stack;
        }
        let Some(class) = self.own_type_class(g) else {
            return stack;
        };
        for &t in &self.type_classes.class(class).items {
            let item = self
                .type_classes
                .item(t)
                .expect("a bond item of a class is in the arena");
            let d = self.bonds[item.bond].d_node;
            let first = self.d_nodes[d].bonds[0];
            let Some(second) = self.bonds[first].pair else {
                continue;
            };
            if self.bonds[first].passive || self.bonds[second].passive {
                continue;
            }
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) {
                continue;
            }
            if self.bonds[item.bond].g_node != self.bonds[second].g_node {
                continue;
            }
            let dependent = self.bonds[first].g_node;
            if !stack.contains(&dependent) {
                stack.push(dependent);
            }
        }
        stack
    }

    /// `DCM2_g_node::find_alternative_resolve()` (0x903600): in a localised mode, a node that can resolve in place of
    /// `g`, or `None`. `p` is the partition of `g` (slot 28). O(b + m) in the bonds of `g` and the members of its type class, plus their resolvable tests.
    ///
    /// 1. `g` must have an active bond at the head of its bond list (+168). Each active bond from the head must have
    ///    a d node that is an equivalence ([`Self::equivalence`]), and its other end must be one partner Q that is in
    ///    no set (`my_set(false)`). The components of `equivalence_constraining(false)` of the d nodes make the mask C.
    /// 2. If `g` has a type class for C (slot 334, `type_class`, in the active tt of the global data): each member X
    ///    of the class (the list +72, from the head) that is not `g`, is in no set, and is not resolved, and whose
    ///    resolvable code (slot 165 with no alt and no stack) is not 0 and not its resolvable type (+288), is a
    ///    candidate. The result is the candidate with the smallest depth (+272), then the smallest key (+264), the
    ///    first one for equal values. A class with no member gives Q in the step 3.
    /// 3. With no class: Q if its resolvable code is not 0 and not its resolvable type.
    ///
    /// Measured with `gdb` in the `api` session of the seed 1782: the localised `re_evaluate_partitions` moves the
    /// point 7 with the ellipse 5 and the point 10 with the point 12 into U, and both resolve as sets.
    fn find_alternative_resolve(&mut self, p: Id<Partition>, g: Id<GNode>) -> Option<Id<GNode>> {
        if !matches!(self.partitions[p].mode, 4 | 5) {
            return None;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        if bonds.first().is_none_or(|&h| self.bonds[h].passive) {
            return None;
        }
        let mut comp = 0;
        let mut partner = None;
        for &h in bonds.iter().take_while(|&&h| !self.bonds[h].passive) {
            let d = self.bonds[h].d_node;
            if !self.equivalence(d) {
                return None;
            }
            comp |= self.equivalence_constraining(d, false).map_or(0, |c| c.0);
            let other = self.bonds[self.bonds[h].pair?].g_node;
            match partner {
                Some(q) if q != other => return None,
                Some(_) => {}
                None if self.my_set(other).is_some() => return None,
                None => partner = Some(other),
            }
        }
        let partner = partner?;
        let tt = self.active_tt(p);
        let members = self
            .type_classes
            .type_class(g, super::type_classes::GComp(comp), tt)
            .map(|c| self.type_classes.class(c).members.clone())
            .unwrap_or_default();
        if !members.is_empty() {
            let mut best: Option<(Id<GNode>, i32, f64)> = None;
            for x in members {
                if x == g || self.my_set(x).is_some() || self.g_resolved(x) {
                    continue;
                }
                let (code, _, _) = self.resolvable_with(x, true, false, false);
                if code == 0 || code == self.g_nodes[x].resolvable_type {
                    continue;
                }
                let (depth, key) = (self.g_nodes[x].depth, self.g_nodes[x].heap_key);
                if best.is_none_or(|(_, d, k)| depth < d || (depth == d && k > key)) {
                    best = Some((x, depth, key));
                }
            }
            return best.map(|(x, _, _)| x);
        }
        let (code, _, _) = self.resolvable_with(partner, true, false, false);
        (code != 0 && code != self.g_nodes[partner].resolvable_type).then_some(partner)
    }

    /// The bond loop of `move_now_resolvable_to_unknown_list` (0x909200, decompiled lines 96 thru 135) for a node `g`
    /// that is not resolvable. O(b) in the active bonds of `g`.
    ///
    /// The loop runs if the manager globals byte +238 (`DCM2_set_curve_length_scaling`) is set or the global data
    /// counts an EQUAL_DISTANCE (+60). For each active bond of `g`, from the head of the list, with the d node D:
    ///
    /// - Without `use_t_nodes`, with the byte +238 and a CURVE_LENGTH D: slot 305 (`solve_object`) of D goes to U if
    ///   it is not in U and not `RESOLVED`. The port has no CURVE_LENGTH d node (a named stop in `add_d`).
    /// - An internal equal distance D (`an_internal_equal_distance`, 0x40b6f0): its equal size (slot 77) goes to U
    ///   (slot 202 with `true`) if it is not in U, is not `RESOLVED`, and has the resolvable type 26 (+288). Then it
    ///   loses bit 29 of +488, and +288 becomes 0.
    fn move_now_resolvable_through_bonds(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if !self.curve_length_scaling() && self.partitions[p].global_data.equal_distances <= 0 {
            return;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if !self.use_t_nodes(p) && self.curve_length_scaling() && self.d_nodes[d].kind.0 == CURVE_LENGTH {
                panic!(
                    "the solve object of a CURVE_LENGTH in move_now_resolvable_to_unknown_list (0x909200) has no port \
                     (task B.3)"
                );
            }
            if !self.an_internal_equal_distance(d) {
                continue;
            }
            let size = self
                .equal_size_of_d(d)
                .expect("slot 77 of an internal equal distance gives its equal size");
            let in_unknown = self.g_nodes[size].links.list() == Some(unknown);
            if !in_unknown && self.g_status(size) != RESOLVED && self.g_nodes[size].resolvable_type == 26 {
                self.move_to_unknown_list(p, size, unknown);
                self.g_nodes[size].flags &= !S_INDEX_SET;
                self.g_nodes[size].resolvable_type = 0;
            }
        }
    }

    /// `DCM2_g_node::move_to_unknown_list(U, b)` (slot 202, 0x5fae90): no move for a node of `resolved_list`. Else
    /// the node goes to the head of U. A chain g node first moves the graph node of each member (the set of a set
    /// member) in the same way (`DCM2_chain_g_node::move_to_unknown_list`, 0x2d6930).
    pub fn move_to_unknown_list(&mut self, p: Id<Partition>, node: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if self.g_nodes[node].links.list() == Some(self.partitions[p].resolved) {
            return;
        }
        if self.g_nodes[node].chain.is_some() {
            // The graph node of each member (`DCM2_g_node::graph_node`, 0x5e52e0): the set of a set member.
            for m in self.chain_data(node).members.clone() {
                let target = self.graph_node(m);
                self.move_to_unknown_list(p, target, unknown);
            }
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
    }

    /// `DCM2_roots::calculate(+128, &keep, view mode 0, allowed)` (0x948440) with `support_h_nodes` (slot 38,
    /// 0x9081f0) and `find_root_number` (slot 39, 0x907f40). O(n).
    ///
    /// A support bond with an associated inequality ([`Self::bond_has_associated_inequality`]) needs the path of the
    /// combinations, which is a named stop. The support bonds are the active bonds, if `n_constraints(true)` is not 0. `find_root_number` drops the types 12,
    /// 15, and the types of the mask 0x308071F7E700843 from 24, and gives:
    ///
    /// - No bond: the root 0.
    /// - More than 2 bonds with the code 31, or more than 4 bonds: −1.
    /// - 1 to 4 bonds: `DCM2_g_g_root`, `DCM2_g_g_g_root`, `DCM2_g_g_g_g_root`, or `DCM2_5g_root`.
    ///
    /// `allowed` is the `DCM2_allowed_roots` value (0x9484b8 thru 0x948515):
    ///
    /// - 0: a negative root gives `false`, and the node keeps its root. Else the root goes to the node.
    /// - 2: a root with the bit 0x200 gives `true`, and the node keeps its root. A negative root has that bit. Else
    ///   the root goes to the node, and the result is `true`.
    /// - Each other value (1 from `unfix_line_unspecified`, 0x433930): the root goes to the node, also a negative
    ///   root, and the result is `true`.
    ///
    /// # Panics
    ///
    /// For 4 support bonds: `DCM2_5g_root` comes with tasks G.6 and G.7. For 3 support bonds: where
    /// [`Self::g_g_g_g_root_keep`] panics.
    pub fn calculate_roots(&mut self, g: Id<GNode>, allowed: i32) -> bool {
        self.calculate_roots_keep(g, allowed, None)
    }

    /// [`Self::calculate_roots`] with the flag `keep` of the caller: `find_root_number` gives it to the root function
    /// of the bonds ([`Self::g_g_root_keep`], [`Self::g_g_g_root_keep`]), and a root construction can write `false`.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::calculate_roots`].
    pub fn calculate_roots_keep(&mut self, g: Id<GNode>, allowed: i32, keep: Option<&mut bool>) -> bool {
        let supports = if self.n_constraints(g, true) == 0 {
            Vec::new()
        } else {
            self.active_bonds(g)
        };
        if supports.iter().any(|&h| self.bond_has_associated_inequality(h)) {
            return self.calculate_roots_for_all_combinations(g, &supports, allowed, keep);
        }
        self.g_nodes[g].root_combinations = None;
        let root = self.find_root_number(g, &supports, keep);
        let keep_old = match allowed {
            0 => root < 0,
            2 => root & AMBIGUOUS_ROOT != 0,
            _ => false,
        };
        if keep_old {
            return allowed == 2;
        }
        self.g_nodes[g].root_number = root;
        true
    }

    /// The path of the combinations of `DCM2_roots::calculate` (0x948440): the byte +48 becomes 0, the
    /// `DCM2_support_h_nodes` of the node (made from `supports` if the node has none), and
    /// `calculate_for_all_combinations` (0x948290). Then `keep` becomes `false`. O(2^k · s) for k inequality supports.
    ///
    /// The vector of the roots gets the count of the combinations (new roots are 0). With `allowed` 2, the root of
    /// each combination with no bit 0x200 goes into its place, and the result is `true`. Else a negative root with
    /// `allowed` 0 resets the roots (`DCM2_roots::reset`, 0x948130: no combination and the root 0) and gives `false`;
    /// each other root goes into its place, and the result is `true`.
    fn calculate_roots_for_all_combinations(
        &mut self,
        g: Id<GNode>,
        supports: &[Id<Bond>],
        allowed: i32,
        keep: Option<&mut bool>,
    ) -> bool {
        self.calculate_roots_for_all_combinations_with(g, supports, allowed, keep, Self::find_root_number)
    }

    /// The body of [`Self::calculate_roots_for_all_combinations`] with the slot 39 (`find_root_number`, the vtable
    /// offset 312) of the node: `find_root` gives the root of one combination. A resolved set gives
    /// [`Self::set_find_root_number_keep`]. O(2^k · s) for k inequality supports.
    pub(crate) fn calculate_roots_for_all_combinations_with(
        &mut self,
        g: Id<GNode>,
        supports: &[Id<Bond>],
        allowed: i32,
        mut keep: Option<&mut bool>,
        mut find_root: impl FnMut(&mut Self, Id<GNode>, &[Id<Bond>], Option<&mut bool>) -> i32,
    ) -> bool {
        if self.g_nodes[g].root_combinations.is_none() {
            let data = crate::system::root_combinations::RootCombinations::new(supports, |h| {
                self.bond_has_associated_inequality(h)
            });
            self.g_nodes[g].root_combinations = Some(Box::new(data));
        }
        let combinations = self.g_nodes[g]
            .root_combinations
            .as_ref()
            .map(|data| data.combinations.clone())
            .unwrap_or_default();
        let mut roots = self.g_nodes[g]
            .root_combinations
            .as_ref()
            .map(|data| data.roots.clone())
            .unwrap_or_default();
        roots.resize(combinations.len(), 0);
        let mut result = true;
        for (i, combination) in combinations.iter().enumerate() {
            let root = find_root(self, g, combination, keep.as_deref_mut());
            if allowed == 2 {
                if root & AMBIGUOUS_ROOT == 0 {
                    roots[i] = root;
                }
                continue;
            }
            if allowed == 0 && root < 0 {
                result = false;
                break;
            }
            roots[i] = root;
        }
        if let Some(keep) = keep {
            *keep = false;
        }
        if !result {
            self.g_nodes[g].root_combinations = None;
            self.g_nodes[g].root_number = 0;
            return false;
        }
        let data = self.g_nodes[g]
            .root_combinations
            .as_deref_mut()
            .expect("the combinations exist");
        data.roots = roots;
        let current = data.roots.get(data.current).copied().unwrap_or(0);
        self.g_nodes[g].root_number = current;
        true
    }

    /// `find_root_number(supports, keep, mode)` (slot 39, 0x907f40) of the g node `g`: refer to
    /// [`Self::calculate_roots`]. O(s).
    ///
    /// # Panics
    ///
    /// For 4 support bonds (`DCM2_5g_root`, tasks G.6 and G.7), and where [`Self::g_g_g_g_root_keep`] panics.
    fn find_root_number(&mut self, g: Id<GNode>, supports: &[Id<Bond>], keep: Option<&mut bool>) -> i32 {
        let kept: Vec<Id<Bond>> = supports
            .iter()
            .copied()
            .filter(|&h| {
                let t = self.d_nodes[self.bonds[h].d_node].kind.0;
                match t {
                    12 | 15 => false,
                    24..=81 => 0x0308_071F_7E70_0843_u64 & (1 << (t - 24)) == 0,
                    _ => true,
                }
            })
            .collect();
        match *kept.as_slice() {
            [] => 0,
            _ if kept.len() > 4 || (kept.len() > 2 && self.g_nodes[g].resolvable_type == 31) => -1,
            [h] => self.g_g_root_keep(h, keep),
            [h1, h2] => self.g_g_g_root_keep(h1, h2, keep),
            [h1, h2, h3] => self.g_g_g_g_root_keep([h1, h2, h3], keep),
            _ => panic!(
                "the root of a node with {} support bonds (DCM2_5g_root) comes with tasks G.6 and G.7",
                kept.len()
            ),
        }
    }

    /// `DCM2_g_node::set_s_index(case)` (0x901f10): `set_case_and_value` on the s index data, then the mask
    /// 0x20000000 of +488.
    pub fn set_s_index_case(&mut self, g: Id<GNode>, case: SIndexCase) {
        let node = &mut self.g_nodes[g];
        let mut s = SIndex {
            value: node.s_index,
            case: node.s_index_case,
        };
        s.set_case_and_value(case);
        (node.s_index, node.s_index_case) = (s.value, s.case);
        node.flags |= S_INDEX_SET;
    }

    /// `DCM2_g_node::set_s_index()` (0x904b30): in the apply-transforms state 11, slot 182 (`calculate_s_index`)
    /// gives the s index data, which goes to the node. Then the mask 0x20000000 of +488.
    pub fn set_s_index(&mut self, g: Id<GNode>) {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(11);
        let s = self.calculate_s_index(g);
        self.globals.apply_state = saved;
        let node = &mut self.g_nodes[g];
        (node.s_index, node.s_index_case) = (s.value, s.case);
        node.flags |= S_INDEX_SET;
    }

    /// `DCM2_g_node::calculate_s_index()` (slot 182, 0x90fa80) for the code 4 and the other codes of the default
    /// path. O(n) in the bonds.
    ///
    /// A node that is not a geometry gives the case 4 (2.0). The stack of [`Self::get_active_bonds`] goes into a
    /// second stack, from the top. The loop drops the type 12, the type 75 of a circle, and the type 46. A drop of
    /// the type 12 or of the type 75 sets a flag. Then, with k the count of the second stack:
    ///
    /// - k = 0: the case 4 (2.0).
    /// - k = 1, with g2 globals byte +8 (correct s indices) clear: the case 4 (2.0). This is the case of the
    ///   modes 1, 2, and 3.
    /// - k = 2: `two_bond_s_index`, the solver of the two bonds.
    /// - k = 3: `three_bond_s_index`, the solver of the three bonds.
    /// - k = 4: `point_4ed_case` for a point, `DCM2_s_e_conp_2d_1a` for an ellipse, and the case 4 (2.0) for each
    ///   other type.
    /// - k more than 4: the case 2 with 0.0.
    ///
    /// The cases go through `LABEL_39` (the s index data of the case 4) and `LABEL_40` (decompiled lines 656 to
    /// 664). `LABEL_40` writes the case (+8) and the value (+0) of the result and releases the two bond stacks. It
    /// does not change the result.
    ///
    /// The bond order (0x90fb7a thru 0x90fc36): the loop takes each bond from the top of the first stack and
    /// pushes it on the second stack, which grows to the front. Thus the order changes two times. The top of the
    /// second stack (`*src[1]`) is the first bond that the loop keeps, in the order of the bond list (+168) from the
    /// head. `src[1] + 8` is the second bond that the loop keeps.
    ///
    /// Measured in the original (`the_plan_of_the_star_and_of_the_chain_in_the_original` of `dcm-oracle`): in the
    /// chain F–P1–P2, P1 with two bonds gets the value 0.042108213082245690 with the case 3.
    ///
    /// # Panics
    ///
    /// For one bond with correct s indices (`s_index_from_one`, task L.6), for a point with four bonds
    /// (`point_4ed_case`, task L.6), for an ellipse with four bonds (task B.3), for the code 1 of a line or a type 4
    /// thru 6 with correct s indices (task L.6), and for the codes with their own s index (5, 7, 12 to 14, 30, and 31,
    /// task B.4). The code 15 gives the case 4, the code 24 the case 4 with the g2 globals byte +8, and the codes 24
    /// and 25 take the default path. The codes 8 and 9 use [`Self::calculate_symmetric_pair_s_index`] and its panics. The
    /// codes 2, 3, and 26, and the code 1 of a line or a type 4 thru 6, give 1.0. The
    /// code 1 of each other type (for example a circle of `split_position`) has the plain path. The code 27 uses
    /// [`Self::two_equal_d_plus_one_s_index`]. For three bonds: the panics of `three_bond_s_index` (for example
    /// the rank test of the local subdiagram of the case 1). For two bonds: a star d node that is not of a midpoint
    /// (task B.4), the correct s indices (task K.5), and the panics of [`GeometrySolver::s_index`], for example a
    /// variable circle (`s_index_from_two_non_rigid`, task G.7).
    #[must_use]
    pub fn calculate_s_index(&mut self, g: Id<GNode>) -> SIndex {
        let node = &self.g_nodes[g];
        if node.chain.is_some() {
            return self.chain_s_index(g);
        }
        if node.public_variable.is_some() {
            return self.public_variable_s_index(g);
        }
        assert!(
            node.variable.is_none(),
            "DCM2_variable_g_node::calculate_s_index (0xb7e3f0) comes with task K.6c"
        );
        match node.resolvable_type {
            // The decompiled lines 221 thru 226: `define_from_single_double(*(+256))`, the value of the s index data of
            // the node. For the codes 22 and 23, `determine_resolve_level` (0x908a00) wrote the estimate of the local
            // subdiagram there (refer to `local_subdiagram_level_want`).
            22 | 23 | 28 | 29 => {
                let mut index = SIndex::new(SIndexCase::LARGE);
                index.define_from_single_double(node.s_index);
                return index;
            }
            27 => {
                let mut index = SIndex::new(SIndexCase::LARGE);
                index.define_from_single_double(self.two_equal_d_plus_one_s_index(g));
                return index;
            }
            10 | 11 => {
                let mut index = SIndex::new(SIndexCase::LARGE);
                index.define_from_single_double(self.calculate_ladder_resolved_set_s_index(g));
                return index;
            }
            // The case 1 (decompiled lines 163 to 178): a line or a type 4 thru 6 gets 1.0, or
            // `position_only_s_index` with correct s indices (g2 globals byte +8). Each other type takes the default
            // path. The codes 2, 3, and 26 get 1.0 (`LABEL_20`). Measured with `gdb` in the generated CAD models of
            // the seeds 17, 24, 43, and 53: the special codes of the calls are 1 only (17, 5, 8, and 1 calls).
            1 | 2 | 3 | 26 => {
                let kind = self.geometry(g).kind.0;
                if node.resolvable_type != 1 || kind == 1 || (4..=6).contains(&kind) {
                    let value = if node.resolvable_type == 1 && self.globals.correct_s_indices_required {
                        self.position_only_s_index(g)
                    } else {
                        1.0
                    };
                    let mut index = SIndex::new(SIndexCase::LARGE);
                    index.define_from_single_double(value);
                    return index;
                }
            }
            8 | 9 => {
                let mut index = SIndex::new(SIndexCase::LARGE);
                index.define_from_single_double(self.calculate_symmetric_pair_s_index(g));
                return index;
            }
            // The decompiled lines 219 and 220, and 227 to 230: the code 15, and the code 24 with the g2 globals byte +8,
            // give the case 4 (`LABEL_23`). The code 24 without the byte takes the default path.
            15 => return SIndex::new(SIndexCase::LARGE),
            24 if self.globals.correct_s_indices_required => return SIndex::new(SIndexCase::LARGE),
            7 => {
                let mut index = SIndex::new(SIndexCase::LARGE);
                index.define_from_single_double(self.calculate_partial_star_s_index(g));
                return index;
            }
            12 => {
                let mut index = SIndex::new(SIndexCase::LARGE);
                index.define_from_single_double(self.calculate_rigid_star_rearrangement_s_index(g));
                return index;
            }
            5 => {
                let mut index = SIndex::new(SIndexCase::LARGE);
                index.define_from_single_double(self.equally_local_pair_s_index(g));
                return index;
            }
            13 | 14 | 30 | 31 => {
                not_in_slice(
                    &format!("the s index of the special resolve {}", node.resolvable_type),
                    0x90_fa80,
                    "B.4",
                );
            }
            _ => {}
        }
        if self.geometries[node.geometry].is_not_geometry() {
            return SIndex::new(SIndexCase::LARGE);
        }
        let active = self.get_active_bonds(g);
        let mut radial = false;
        let mut stack: Vec<Id<Bond>> = Vec::with_capacity(active.len());
        for &h in active.iter().rev() {
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            let own = self.geometry(self.bonds[h].g_node).kind;
            match kind {
                12 => radial = true,
                75 if is_circle(own) => radial = true,
                46 => {}
                // `get_active_bonds` drops the type 71, thus `compute_from_t_value` does not run.
                _ => stack.push(h),
            }
        }
        // The top of the stack is the last item.
        match *stack.as_slice() {
            [] => SIndex::new(SIndexCase::LARGE),
            [_] if !self.globals.correct_s_indices_required => SIndex::new(SIndexCase::LARGE),
            // The case 1 with the correct s indices (decompiled lines 355 to 378): slot 326 of the d node loads the
            // bond with the node and no value (`load_into_bond(b, h, g, false)`), and a solver of that bond gives
            // `s_index(true)`.
            [h] => {
                let (b, _) = self.load_into_bond_with_node(h, g, false);
                GeometrySolver::new(vec![b]).s_index(true)
            }
            [h2, h1] => self.two_bond_s_index(g, h1, h2, radial),
            [h3, h2, h1] => self.three_bond_s_index(g, [h1, h2, h3]),
            // Decompiled lines 776 to 868: the type of the geometry of the node (+208, +24) selects the path.
            [_, _, _, _] => match self.geometries[node.geometry].kind.0 {
                0 => not_in_slice(
                    "DCM2_midpoint_index::point_4ed_case (the s index of a point with four bonds)",
                    0x90_fa80,
                    "L.6",
                ),
                3 => not_in_slice(
                    "DCM2_s_e_conp_2d_1a (the s index of an ellipse with four bonds)",
                    0x90_fa80,
                    "B.3",
                ),
                _ => SIndex::new(SIndexCase::LARGE),
            },
            // The `default` of the switch (decompiled lines 869 to 872).
            _ => SIndex {
                value: 0.0,
                case: SIndexCase::ZERO,
            },
        }
    }

    /// `DCM2_g_node::get_active_bonds(stack)` (0x905980) for the codes other than 8 and 9. The result is the stack:
    /// the first item is the bottom, and the last item is the top. O(n) in the active bonds, and O(n·b) for the code
    /// 6.
    ///
    /// The code 6 gives the external bonds of the set of the kind +292 ([`Self::find_external_bonds`]). For each
    /// other code, the code goes over the first (active count, +16) bonds of the list +168 from the head. It drops a
    /// bond whose d node has the bit 2 at +296, the types 71 and 46, the second and the next bonds of the type 12, and
    /// the bonds for which slot 79 (`a_pgm_loop_spoke_d_node`) is true: the PGM spokes. The other bonds go on the stack in the order of the list. At the end, a node with the dangling flag
    /// (the mask 1 of +491) gets `remove_dangling` (0x9056c0, of the module `dangling`).
    ///
    /// # Panics
    ///
    /// For the codes 8 and 9 (`get_symmetric_pair_bonds`, task B.4), and for the panics of
    /// [`Self::find_external_bonds`].
    #[must_use]
    pub fn get_active_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut stack = self.get_active_bonds_of_code(g);
        if self.g_nodes[g].flags & DANGLING != 0 {
            self.remove_dangling(&mut stack);
        }
        stack
    }

    /// The switch on the resolvable type of [`Self::get_active_bonds`]. O(n) in the active bonds.
    fn get_active_bonds_of_code(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let node = &self.g_nodes[g];
        match node.resolvable_type {
            6 => return self.find_external_bonds(g, node.set_bond_type),
            8 | 9 => not_in_slice("get_symmetric_pair_bonds of get_active_bonds", 0x90_5980, "B.4"),
            _ => {}
        }
        let mut equal_radius = 0;
        let mut stack = Vec::new();
        for h in self.active_bonds(g) {
            let d = &self.d_nodes[self.bonds[h].d_node];
            if d.flags & D_FLAG_2 != 0 || matches!(d.kind.0, 71 | 46) {
                continue;
            }
            if d.kind.0 == 12 {
                equal_radius += 1;
                if equal_radius != 1 {
                    continue;
                }
            }
            if self.is_pgm_spoke(self.bonds[h].d_node) {
                continue;
            }
            stack.push(h);
        }
        stack
    }

    /// `DCM2_g_node::position_only_s_index()` (0x905bc0) of the line `g` with the code 1, which `calculate_s_index`
    /// calls with the correct s indices (the g2 globals byte +8). O(n) in the active bonds.
    ///
    /// 1. The types 4 to 6 give 1.0.
    /// 2. The stack of [`Self::get_active_bonds`], from the top: the first d node that is not an angle (slot 204) and
    ///    that has an active centre component (slot 304). With no such d node, or with a d node of a type other than
    ///    41 (`AXIS_SYMMETRY`), the result is 1.0.
    /// 3. With gact and goth the two ends of its star: a gact that is not a line gives 1.0.
    /// 4. Else, with the directions d1 of gact, d2 of goth, and d of `g` (geometry slot 172, `direction(true,
    ///    true)`), and s = −1.0 if the root 1 of the dimension data of the d node (slot 40, +104) is 2, else 1.0: the
    ///    result is |(d1 + s·d2) · d| · 0.5 (`D3U_vec2::operator%`, the scalar product).
    fn position_only_s_index(&self, g: Id<GNode>) -> f64 {
        if (4..=6).contains(&self.geometry(g).kind.0) {
            return 1.0;
        }
        let stack = self.get_active_bonds(g);
        let Some(&h) = stack.iter().rev().find(|&&h| {
            let d = self.bonds[h].d_node;
            !self.slot_204_angle(d) && self.active_centre_component(d)
        }) else {
            return 1.0;
        };
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind.0 != 41 {
            return 1.0;
        }
        let star = self
            .star_of_d(d)
            .expect("an AXIS_SYMMETRY d node is a star d node (slot 279)");
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        if self.geometry(gact).kind != GeometryKind::LINE {
            return 1.0;
        }
        let view = self.bond_globals().view;
        let d1 = self.bond_geometry(gact).direction(&view);
        let d2 = self.bond_geometry(goth).direction(&view);
        let sign = if self.d_nodes[d].data.roots[1] == 2 { -1.0 } else { 1.0 };
        let direction = self.bond_geometry(g).direction(&view);
        (d1 + d2 * sign).dot(direction).abs() * 0.5
    }

    /// The case 2 of the bond count in `DCM2_g_node::calculate_s_index` (decompiled lines 379 to 655). h1 is the
    /// top of the stack (`*src[1]`), and h2 is the bond below it. `radial` is the flag of the dropped types 12 and
    /// 75. O(n) in the bonds.
    ///
    /// The steps of the original:
    ///
    /// 1. `load_into_bond(b, h, node, true)` (d node slot 326, 0x682450) for h1, then for h2
    ///    ([`Self::load_into_bond_of_node`]). The node argument changes the bond only for a circle node. The port does
    ///    the writes of the two loaders first ([`Self::load_into_bond_writes`], measured with `gdb` at 0x910172 and
    ///    0x910194: a renormalised d node and an internal equal distance), then the two loads.
    /// 2. If the d node is not a star node (slot 279, `star_node` 0x269300, `false` for a plain d node) and does not
    ///    have the type 73: `load_geom(geometry, false)` and `load_geom_f(partner)`, with the geometries of
    ///    `offset_base` (slot 13 of the node data +120), which is the node itself. The port loads the same
    ///    geometries again.
    /// 3. Two `DCM2_copy_geometry` objects, which only [`Self::map_set_resolve_bond`] (the code 6) uses. With the
    ///    correct s indices (the g2 globals byte +8), the code 6 maps the bond h2 into the frame of h1 if the partner of
    ///    h2 has a position (the type bits 0xF047F), else h1 into the frame of h2 if the partner of h1 has a position.
    ///    Then `add_support_relationships(h1, h2, b1, b2)` (0x904cf0,
    ///    [`Self::add_support_relationships`]) gives b1 an entry for b2 and b2 an entry for b1
    ///    ([`crate::construct::bond::BondData::add_support_relationship`]), which the s index functions read.
    /// 4. The solver of the two bonds ([`GeometrySolver::from_two`]). The byte +1657 becomes `code == 1`.
    /// 5. A point between two perpendicular lines gives the case 4, with no more steps
    ///    ([`Self::point_on_perpendicular_directed_lines`]).
    /// 6. Without the correct s indices: a point with two COINCIDENT bonds in one identity class (+144), to a
    ///    circle and to a line, gives the case 4 if the line holds the concentric point of the circle
    ///    ([`Self::point_on_line_through_centre`]). The case 4 is the result, with no more steps.
    /// 7. The byte +1688 is `true` if the identity class (+144) of the g node of h1 is more than 0, and the g node of
    ///    h2 has the same class. For the code 6, the two bonds can be on two members of the set.
    /// 8. A variable circle (`a_variable_circle`) with no bond of the types 12 and 75 (`radial`) gets
    ///    [`GeometrySolver::set_geometry`] with the geometry of the node ([`SolverGeometry::Moving`] if the node is the
    ///    g node of h1, else [`SolverGeometry::Other`]), and the byte +1656 becomes 0. For the code 6,
    ///    [`Self::variable_radius_set`] with the kind +292 is also necessary.
    /// 9. [`GeometrySolver::s_index`] with `true`. In a localised mode, a result that is not the case 4 and not below
    ///    sin 5 degrees can change with [`Self::disconnector_s_index`].
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::disconnector_s_index`] and of [`Self::map_set_resolve_bond`], for an error of
    /// [`Self::add_support_relationships`], and for the panics of [`Self::load_into_bond_of_node`] and
    /// [`GeometrySolver::s_index`].
    fn two_bond_s_index(&mut self, g: Id<GNode>, h1: Id<Bond>, h2: Id<Bond>, radial: bool) -> SIndex {
        let writes = [h1, h2].map(|h| self.load_into_bond_writes(h, true));
        let node = &self.g_nodes[g];
        let correct = self.globals.correct_s_indices_required;
        let relationship = if correct {
            self.add_support_relationships(h1, h2).unwrap_or_else(|reason| {
                panic!("{reason}: add_support_relationships (0x904cf0) of calculate_s_index comes with task K.5")
            })
        } else {
            None
        };
        let mut bonds = [(h1, &writes[0]), (h2, &writes[1])].map(|(h, w)| {
            self.load_written_into_bond_with_node(h, self.bonds[h].g_node, true, w)
                .0
        });
        for (b, h) in bonds.iter_mut().zip([h1, h2]) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind.0;
            // Slot 279 (`star_node`) of a star d node (a midpoint star, a rigid star of the types 40 to 42, 64, and 65)
            // is not null: its loader (slot 326, for example 0x682c30 of a rigid star) keeps its geometries.
            assert!(
                !matches!(kind, 40..=42 | 64 | 65) || self.globals.options.get(SYMMETRY_DISTANCE_SOLVING) != 0,
                "one_star_bond_plus_s_index (0x58b1e0) of option 17501 at 0 comes with task B.4"
            );
            if kind != 73 && self.star_of_d(d).is_none() {
                b.load_geom(self.bond_geometry(self.bonds[h].g_node), false);
                b.load_geom_f(self.bond_geometry(self.other_node(h)));
            }
        }
        // The g2 globals byte +8 (read directly at 0x9101c6 and 0x9101e3): for the code 6, `map_set_resolve_bond`
        // (0x90f7b0) maps the bond h2 into the frame of the bond h1 if the partner of h2 has a position (the type
        // bits 0xF047F), else the bond h1 into the frame of h2 if the partner of h1 has a position.
        // `mapped` is the index of the bond that holds the copies of `map_set_resolve_bond`.
        let mut mapped = None;
        if correct && node.resolvable_type == 6 {
            let position = |h: Id<Bond>| self.geometry(self.other_node(h)).type_bit & 0xF_047F != 0;
            let [b1, b2] = &mut bonds;
            if position(h2) {
                self.map_set_resolve_bond(b1, b2);
                mapped = Some(1);
            } else if position(h1) {
                self.map_set_resolve_bond(b2, b1);
                mapped = Some(0);
            }
        }
        // `add_support_relationships(h1, h2, b1, b2)` (0x904cf0): b1 gets the entry for b2, then b2 for b1. The keys
        // stand for the partner geometries (+8) that `support_relationship` compares.
        if let Some((kind, value)) = relationship {
            let [k1, k2] = [h1, h2].map(|h| u32::try_from(self.other_node(h).slot()).expect("a slot fits in 32 bits"));
            bonds[0].support_key = Some(k1);
            bonds[1].support_key = Some(k2);
            bonds[0].add_support_relationship(k2, kind, value.unwrap_or(0.0));
            bonds[1].add_support_relationship(k1, kind, value.unwrap_or(0.0));
        }
        let [b1, b2] = bonds;
        let code = node.resolvable_type;
        let mut solver = GeometrySolver::from_two(b1, b2);
        solver.translate_only = code == 1;
        if self.point_on_perpendicular_directed_lines(h1, h2) {
            return SIndex::new(SIndexCase::LARGE);
        }
        // 0x910303 (decompiled line 490): `correct_s_indices_required` selects the test of the case 4.
        let case_4 = if self.correct_s_indices(self.partition_of(g)) {
            self.correct_two_bond_case_4(h1, h2)
        } else {
            self.point_on_line_through_centre(h1, h2)
        };
        if case_4 {
            return SIndex::new(SIndexCase::LARGE);
        }
        // 0x9103e1 thru 0x910403 (decompiled lines 612 to 616): the classes of the g nodes of the two bonds. For the
        // code 6, the two bonds can be on two members of the set.
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let class = self.g_nodes[g1].identity_class;
        solver.same_identity_class = class > 0 && self.g_nodes[g2].identity_class == class;
        if self.a_variable_circle(g) && !radial && (code != 6 || self.variable_radius_set(g, node.set_bond_type)) {
            // `set_geometry` with the geometry of the node (+208). If the node is the g node of h1, that geometry is
            // the geometry that moves in bond 0 (`load_geom` of the node itself). Else (for example a bond of a split
            // child, or of a member of a set) the pointer is a different geometry.
            if g1 == g {
                solver.set_geometry(SolverGeometry::Moving);
            } else {
                solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
            }
        }
        let mut s = solver.s_index(true);
        // Decompiled lines 625 to 641: in a localised mode (4 or 5), a result that is not the case 4 and not below
        // the threshold of `below_localised_solving_threshold` (0x637dd0, sin 5 degrees) goes to
        // `disconnector_s_index` with the stack of the two supports and the same solver. Its value replaces the value
        // of the result, and `set_case_from_value` runs two times.
        if s.case != SIndexCase::LARGE
            && matches!(self.partitions[self.partition_of(g)].mode, 4 | 5)
            // A NaN is not below the threshold.
            && s.value.partial_cmp(&crate::resolve::s_index::BAD_BUT_ALLOWED) != Some(std::cmp::Ordering::Less)
            && let Some(shallow) = self.disconnector_shallow_supports(g, &[h1, h2])
        {
            // A result with no construction needs no copy of the solver, which a spline geometry does not permit.
            let v = match self.disconnector_without_solver(g, &shallow, solver.apply) {
                Some(v) => v,
                None => {
                    let mut solver = solver.detached("DCM2_g_node::disconnector_s_index", 0x90_ab70, "B.3");
                    let owners = [writes[0].owner, writes[1].owner];
                    self.disconnector_s_index(g, &[h1, h2], &shallow, &owners, mapped, &mut solver)
                }
            };
            if let Some(v) = v {
                s.value = v;
                s.set_case_from_value();
                s.set_case_from_value();
            }
        }
        s
    }

    /// `map_set_resolve_bond(reference, map, A, B)` (0x90f7b0, a static function of `calculate_s_index`): map the bond
    /// `map` of one member of a possibly resolvable set into the frame of the bond `reference` of a different member.
    /// O(1).
    ///
    /// 1. The copies A and B (`DCM2_copy_geometry::reset_original`, 0x5bc390) of the geometry that moves (+0) and of
    ///    the partner (+8) of `map`. `reset_original` calls slot 0 (`DCM2_geometry::base_copy`, 0x5b1800) with the
    ///    original, thus a copy keeps the transforms of the original.
    /// 2. If the geometry that moves of `reference` is a line (+140 is 1) and the directions of the two bonds
    ///    (`gm_direction`) have a negative dot product, A gets a half turn about the value of `map` (`gm_value`):
    ///    `set_rotation(p, 0.0, −1.0, Lg)` with the linear accuracy of the g2 globals (+88).
    /// 3. `DCM2_gm_align(T, A, reference +0, null, null, true)` (0x5c7260) from the identity. A success moves A and B
    ///    by T.
    /// 4. `load_geom(A, false)` and `load_geom_f(B)` into `map`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::gm_align_geometries`] (the types of A that it does not have).
    fn map_set_resolve_bond(
        &self,
        reference: &crate::construct::bond::BondData,
        map: &mut crate::construct::bond::BondData,
    ) {
        use crate::construct::geometry::BondGeometry;
        let view = map.globals.view;
        let mut a = BondGeometry {
            copy: true,
            ..*map.moving()
        };
        let mut b = BondGeometry {
            copy: true,
            ..*map.fixed()
        };
        if reference.moving_kind == GeometryKind::LINE && reference.gm_direction().dot(map.gm_direction()) < 0.0 {
            let mut half = crate::model::transform::Transform2d::IDENTITY;
            half.set_rotation_about(map.gm_value(), 0.0, -1.0, map.globals.accuracy);
            a.apply_transform(&half, &view);
        }
        let (t, aligned) = self.gm_align_geometries(&a, reference.moving(), None, true);
        if aligned {
            a.apply_transform(&t, &view);
            b.apply_transform(&t, &view);
        }
        map.load_geom(a, false);
        map.load_geom_f(b);
    }

    /// The test of a point between two perpendicular lines in `calculate_s_index` (decompiled lines 466 to 489,
    /// before the test of 0x910303). The result is `true` (the case 4, `LABEL_134`) if all these conditions are true:
    ///
    /// 1. The g node of h1 is a point, and the other nodes of h1 and h2 are lines.
    /// 2. Option 17402 (`FPOINT_ON_PERP_LINES_55074`, 1 by default) is not 0.
    /// 3. The d nodes of h1 and h2 have the type `COINCIDENT` (d +236), and slot 286 (`directed_support_d_node`) of
    ///    one of them is not null. Only a `DCM2_directed_support_d_node` (0x416dc0) gives a d node. The base function
    ///    (0x287990) gives null.
    /// 4. `DCM2_g_node::perpendicular` (0x48d0d0) of the two lines ([`Self::perpendicular`]).
    ///
    /// Measured with `gdb` in the generated wide model of the seed 173: each of the two points of a directed distance
    /// along a locked line gets the case 4 (2.0) from this test. O(1).
    fn point_on_perpendicular_directed_lines(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let (a, b) = (self.other_node(h1), self.other_node(h2));
        if self.geometry(self.bonds[h1].g_node).kind != GeometryKind::POINT || !line(a) || !line(b) {
            return false;
        }
        if self.globals.options.get(POINT_ON_PERPENDICULAR_LINES) == 0 {
            return false;
        }
        let (d1, d2) = (
            &self.d_nodes[self.bonds[h1].d_node],
            &self.d_nodes[self.bonds[h2].d_node],
        );
        let support = |d: &DNode| matches!(d.directed_class, Some(super::directed::DirectedClass::Support { .. }));
        d1.kind == ConstraintKind::COINCIDENT
            && d2.kind == ConstraintKind::COINCIDENT
            && (support(d1) || support(d2))
            && self.perpendicular(a, b)
    }

    /// The test of `calculate_s_index` without the correct s indices (0x9109d9 thru 0x910ae6, decompiled lines 587
    /// to 609) for the two bonds h1 and h2 of one node. O(n + b) in the nodes and bonds that
    /// [`Self::concentric_point`] and [`Self::all_coincident_to`] read.
    ///
    /// The result is `true` (the case 4, `LABEL_134`) if all these conditions are true:
    ///
    /// 1. The g node of h1 is a point.
    /// 2. The d nodes of h1 and h2 have the type `COINCIDENT` (d +236).
    /// 3. The identity class (+144) of the g node of h1 is more than 0, and the g node of h2 has the same class.
    /// 4. The other node of h1 is a circle (the types 2 and 12) and the other node of h2 is a line, or the reverse.
    ///    Two circles give `false`.
    /// 5. The circle has a concentric point (`concentric_point(false)`), and the line has a `COINCIDENT` bond to the
    ///    identity class of that point (`all_coincident_to`).
    ///
    /// Measured with `gdb` in `g7_comsol_arc`: each end point of the arc gives `true`.
    fn point_on_line_through_centre(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let coincident = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT;
        if self.geometry(g1).kind != GeometryKind::POINT || !coincident(h1) || !coincident(h2) {
            return false;
        }
        let class = self.g_nodes[g1].identity_class;
        if class <= 0 || class != self.g_nodes[g2].identity_class {
            return false;
        }
        let (a, b) = (self.other_node(h1), self.other_node(h2));
        let (ka, kb) = (self.geometry(a).kind, self.geometry(b).kind);
        let line = GeometryKind::LINE;
        let (circle, line) = if is_circle(ka) && kb == line {
            (a, b)
        } else if is_circle(kb) && ka == line {
            (b, a)
        } else {
            return false;
        };
        self.concentric_point(circle, false)
            .is_some_and(|point| self.all_coincident_to(line, point))
    }

    /// The test of `calculate_s_index` with `correct_s_indices_required` (0x910303 thru 0x9109d4, decompiled lines
    /// 492 to 584) for the two bonds h1 and h2 of one node. The result is `true` for the case 4 (`LABEL_134`). O(b) in
    /// the bonds that the tests read.
    ///
    /// The g nodes of h1 and h2 must have one identity class (+144, more than 0), and the two d nodes the type
    /// COINCIDENT or TANGENT. With a and b the other nodes of h1 and h2, the type of the g node of h1 selects the test:
    ///
    /// - A line: `any_coincident_to(a, b)`, or `any_tangent_to(a, b)` with two circles (the types 2 and 12).
    /// - A circle: `any_coincident_to(a, b)`. The original also calls `any_tangent_to(a, b)` and ignores its result.
    /// - A point: `any_tangent_to(a, b)` with a and b in different identity classes and geometries that are not
    ///   equivalent. Else a circle a and a line b with `any_coincident_to(b, concentric_point(a))`, or a line a and a
    ///   circle b with `any_coincident_to(a, concentric_point(b))`.
    ///
    /// # Panics
    ///
    /// Where [`Self::full_components_equivalent`] panics.
    fn correct_two_bond_case_4(&self, h1: Id<Bond>, h2: Id<Bond>) -> bool {
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let class = self.g_nodes[g1].identity_class;
        let near = |h: Id<Bond>| {
            matches!(
                self.d_nodes[self.bonds[h].d_node].kind,
                ConstraintKind::COINCIDENT | ConstraintKind::TANGENT
            )
        };
        if class <= 0 || class != self.g_nodes[g2].identity_class || !near(h1) || !near(h2) {
            return false;
        }
        let (a, b) = (self.other_node(h1), self.other_node(h2));
        let circle = |n: Id<GNode>| is_circle(self.geometry(n).kind);
        let line = |n: Id<GNode>| self.geometry(n).kind == GeometryKind::LINE;
        match self.geometry(g1).kind.0 {
            1 => self.any_coincident_to(a, b) || (self.any_tangent_to(a, b) && circle(a) && circle(b)),
            2 => self.any_coincident_to(a, b),
            0 => {
                if self.any_tangent_to(a, b) {
                    let ca = self.g_nodes[a].identity_class;
                    if (ca <= 0 || ca != self.g_nodes[b].identity_class) && !self.full_components_equivalent(a, b) {
                        return true;
                    }
                }
                let through = |c: Id<GNode>, l: Id<GNode>| {
                    self.concentric_point(c, false)
                        .is_some_and(|point| self.any_coincident_to(l, point))
                };
                (circle(a) && line(b) && through(a, b)) || (circle(b) && line(a) && through(b, a))
            }
            _ => false,
        }
    }

    /// `DCM2_g_node::any_coincident_to(other)` (0x5f2f30): `true` if a COINCIDENT bond of `g` (`store_all_bonds`) has
    /// an other node in the identity class (+144, more than 0) of `other`. O(b).
    pub(crate) fn any_coincident_to(&self, g: Id<GNode>, other: Id<GNode>) -> bool {
        self.any_bond_to_class(g, ConstraintKind::COINCIDENT, other)
    }

    /// `DCM2_g_node::any_tangent_to(other)` (0x5f2e40): as [`Self::any_coincident_to`] for the TANGENT bonds. O(b).
    fn any_tangent_to(&self, g: Id<GNode>, other: Id<GNode>) -> bool {
        self.any_bond_to_class(g, ConstraintKind::TANGENT, other)
    }

    /// The walk of `any_coincident_to` and `any_tangent_to`: the bonds of `kind` of `g` and the identity class of the
    /// other node of each bond. O(b).
    fn any_bond_to_class(&self, g: Id<GNode>, kind: ConstraintKind, other: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, kind, None, &mut stack);
        let class = self.g_nodes[other].identity_class;
        stack.iter().rev().any(|&h| {
            let c = self.g_nodes[self.other_node(h)].identity_class;
            c > 0 && c == class
        })
    }

    /// `DCM2_geometry::equivalent(geometry(a), g_comp(a), geometry(b), g_comp(b))` (0x5cab40) with the full components
    /// of the two types. A component that is not 1, 512, or 1024 is the full component of its type, thus the result is
    /// `DCM2_geometry::identical(a, b, L, A, false)` ([`crate::construct::identical::identical`]). O(1).
    ///
    /// # Panics
    ///
    /// For a point (the component 512) and for a geometry with no cache (the reads of a part child): task B.6.
    fn full_components_equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        use super::type_classes::equivalent::full_component;
        let (ca, cb) = (
            full_component(self.geometry(a).kind).0,
            full_component(self.geometry(b).kind).0,
        );
        if matches!(ca, 1 | 512 | 1024) || matches!(cb, 1 | 512 | 1024) {
            not_in_slice(
                "DCM2_geometry::equivalent of a point in calculate_s_index",
                0x5c_ab40,
                "B.6",
            );
        }
        if self.geometry(a).frustum_reads || self.geometry(b).frustum_reads {
            not_in_slice(
                "DCM2_geometry::equivalent of a geometry with no cache in calculate_s_index",
                0x5c_ab40,
                "B.6",
            );
        }
        let r = &self.globals.resolutions;
        let view = self.bond_globals().view;
        let (x, y) = (self.bond_geometry(a), self.bond_geometry(b));
        crate::construct::identical::identical(&x, &y, r.linear, r.angular, false, &view)
    }
}
