//! The lock r nodes: `DCM2_lock_r_node` (the types 32 to 34, constructor 0x941e70, vtable 0xe11670).
//!
//! `add_r` (0x650d00) makes a lock r node for `DCM_LOCK_WHOLE` (32), `DCM_LOCK_CENTRE` (33), and `DCM_LOCK_DIRECTION`
//! (34). The lock r node is an r node with four more fields ([`super::nodes::LockData`]). Its vtable replaces these slots of the
//! vtable of `DCM2_r_node` (0xe0fa80): 37 (`clean_up`), 43 (`set_output_status`), 51 (`initialise`), 52
//! (`activate`), 64 (`n_constraints`), 89 (`prepare_for_resolve`), 107 (`satisfied`), 124
//! (`requires_construction`), 132 (`allocate_foa_data`), 136 (`make_dormant`), 143 (`can_jiggle`), 150 and 151
//! (the export), 153 (`lock_r_node`), 155 (`fixing`), and 172 (`impose_on_classes`).
//!
//! In each full solve, the initialise of the lock (slot 51) changes the lock into internal nodes. A lock direction
//! on a free line makes an internal fixed line and a PARALLEL between the line and the internal line, in the system
//! dimension list (+144). Then the radius bond of the lock becomes passive and the lock gets the internal status
//! `REDUNDANT`. The solve sees only the PARALLEL. `clean_up_nodes` erases the internal nodes, and the lock gets null
//! pointers again. A lock centre makes an internal fixed point and a CONCENTRIC in the same way. A lock whole makes no
//! internal node: it fixes its free geometry (the byte +252), and its `clean_up` releases the geometry again.
//!
//! Measured in `x2_comsol_model3` with `gdb` (counting breakpoints on the slots above): the constructor, then one
//! `initialise` from `DCM2_r_node_list::initialise` (0x72ea71) in the first `re_evaluate`, with `lock_direction`,
//! `DCM2_new_internal_line`, two `collect_constraint_loops`, and `DCM2_hr_node::passify`. Then four times
//! `set_output_status` and `process_status` (from `process_statuses`, 0x64836c and 0x648269) and `satisfied` (from
//! 0x63b81e), and one `clean_up` (from `DCM2_r_node_list::clean_up`, 0x72ef84). The other slots got no hit.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{DNode, FixedState, GNode, Geometry, RNode, RadiusBond};
use super::statuses::worse_d_node_status;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_head, move_to_list, move_to_tail, nodes_of};

/// The factor of the base point of the internal line of `lock_direction` (0x942240): the double at 0xba50e8
/// (0.2342465465, read with `gdb`).
const LOCK_DIRECTION_FACTOR: f64 = f64::from_bits(0x3fcd_fbca_7435_8f8d);

/// The internal status `REDUNDANT` (15), which `prepare_for_resolve` (0x942f10) writes (`mov esi, 0Fh` at 0x943cea).
const REDUNDANT: i32 = 15;

/// The public d status `D_UNKNOWN` (0).
const D_UNKNOWN: i32 = 0;

/// The public d status `D_BETWEEN_FIXED` (1).
const D_BETWEEN_FIXED: i32 = 1;

/// The public d status `D_OVER_DEFINED` (3).
const D_OVER_DEFINED: i32 = 3;

/// Bit 21 of the d node flag word +296: `lock_centre` (0x942160) and `lock_direction` (0x942240) set it on their
/// internal constraint. The reader is not known.
pub const D_LOCK_CONSTRAINT: u32 = 0x20_0000;

/// The type bits of a set geometry (0x4000380): `lock_direction` and `lock_centre` read them.
const SET_BITS: u32 = 0x0400_0380;

/// The sequence of the slot 51 calls (`initialise`) of `DCM2_r_node_list::initialise(a1)` (0x72e8c0). O(n).
///
/// The argument gives the r nodes of the list from the head, each with the type of a lock r node, or `None` for a
/// different r node. Slot 153 (`lock_r_node`) of `DCM2_r_node` (0x287aa0) gives null, and slot 153 of
/// `DCM2_lock_r_node` (0x944770) gives the node. The walk from the head initialises each r node that is not a lock
/// immediately (0x72e9cb). It pushes a `DCM_LOCK_WHOLE` (the type +236 is 32) onto a first stack (0x72eac0), and
/// each other lock onto a second stack (0x72e965). After the walk, the first stack (0x72ea1b) and then the second
/// stack (0x72ea6b) give their nodes. Each stack gives its nodes in the opposite sequence of the walk.
///
/// Thus the locks come after the other r nodes, and in the opposite sequence of the list. Measured with `gdb` in
/// `vt_rectangle_sides`: the radius list (lock of 13, lock of 21) gives `DCM2_new_internal_line` (0x662a70) first
/// for the line 21, then for the line 13.
pub(crate) fn r_node_initialise_sequence<T: Copy>(nodes: &[(T, Option<ConstraintKind>)]) -> Vec<T> {
    let plain = nodes.iter().filter(|(_, lock)| lock.is_none());
    let whole = nodes
        .iter()
        .rev()
        .filter(|(_, lock)| *lock == Some(ConstraintKind::LOCK_WHOLE));
    let other = nodes
        .iter()
        .rev()
        .filter(|(_, lock)| lock.is_some_and(|kind| kind != ConstraintKind::LOCK_WHOLE));
    plain.chain(whole).chain(other).map(|&(node, _)| node).collect()
}

impl<F: Application> System<F> {
    /// `DCM2_lock_r_node::initialise(a1, a2, a3)` (slot 51, 0x943c40): `DCM2_v_node::initialise` (the status steps of
    /// [`Self::initialise_r_node`]), then slot 52 ([`Self::activate_lock_r_node`]). O(1).
    ///
    /// Different from `DCM2_r_node::initialise` (0x943780), the lock does not clear the dword +248 and does not call
    /// `update_type_classes`.
    ///
    /// # Panics
    ///
    /// As [`Self::prepare_lock_for_resolve`].
    pub(crate) fn initialise_lock_r_node(&mut self, r: Id<RNode>) {
        self.initialise_r_node(r);
        self.activate_lock_r_node(r);
    }

    /// `DCM2_lock_r_node::activate(a1)` (slot 52, 0x943b60). O(1).
    ///
    /// 1. `DCM2_v_node::activate(true)` (0xb85610): the bit 0x40 of +228 and the variable (+128, null) have no state
    ///    in the port.
    /// 2. `DCM2_ap_node::activate` (0x61dab0) of the radius bond (+120): [`Self::activate_radius_bond`].
    /// 3. `count_dimension` (0x5a62e0) of the type on the global data of the partition (+56): the lock counter +196.
    /// 4. Slot 89 is `DCM2_lock_r_node::prepare_for_resolve`, thus the inline copy runs:
    ///    [`Self::prepare_lock_for_resolve`].
    ///
    /// # Panics
    ///
    /// As [`Self::prepare_lock_for_resolve`].
    pub(crate) fn activate_lock_r_node(&mut self, r: Id<RNode>) {
        let bond = self.r_nodes[r].bond;
        self.activate_radius_bond(bond);
        let p = self.partition_of_r(r);
        let kind = self.r_nodes[r].kind.0;
        self.partitions[p].global_data.count_dimension(kind);
        self.prepare_lock_for_resolve(r);
    }

    /// `DCM2_lock_r_node::prepare_for_resolve(a1, a2, a3)` (slot 89, 0x942f10). O(1).
    ///
    /// A lock with an internal constraint (+256) does not change. Else the type selects [`Self::lock_centre`] (33),
    /// [`Self::lock_direction`] (34), or [`Self::lock_whole`] (32). Then `DCM2_hr_node::passify` (0x61e0d0) of the
    /// radius bond ([`Self::passify_radius_bond`]) and slot 29 (`DCM2_r_node::set_status`, 0x942a30), which is
    /// `DCM2_s_node::set_status(REDUNDANT, false)`: the status 15 in the slot of the state.
    ///
    /// A `DCM_LOCK_WHOLE` makes no internal constraint, thus each call runs `lock_whole` again. After the first call
    /// the geometry is fixed, and `lock_whole` does nothing.
    ///
    /// # Panics
    ///
    /// As [`Self::lock_whole`], [`Self::lock_centre`], and [`Self::lock_direction`].
    pub(crate) fn prepare_lock_for_resolve(&mut self, r: Id<RNode>) {
        let lock = self.r_nodes[r]
            .lock
            .expect("prepare_for_resolve (0x942f10) needs a lock r node");
        if lock.constraint.is_some() {
            return;
        }
        match self.r_nodes[r].kind {
            ConstraintKind::LOCK_CENTRE => self.lock_centre(r),
            ConstraintKind::LOCK_DIRECTION => self.lock_direction(r),
            ConstraintKind::LOCK_WHOLE => self.lock_whole(r),
            _ => return,
        }
        let bond = self.r_nodes[r].bond;
        self.passify_radius_bond(bond);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = REDUNDANT;
    }

    /// `DCM2_lock_r_node::lock_whole()` (0x941fd0). O(b) in the radius bonds of the geometry node, for
    /// `fixing_by_lock`.
    ///
    /// A geometry node g that is not free (`DCM2_g_node::free`, 0x5e5510: the fixed state +140 is more than 1) does
    /// not change. Else:
    ///
    /// 1. Slot 149 of g (`external_equal_dist`) gives null for a node that is not a size of the application. For a
    ///    size, the other branch makes an internal `DCM2_r_node` at +264 with the size (slot 377): the port stops by
    ///    name. Else +264 stays null.
    /// 2. The byte +252 (`fixing`) becomes 1.
    /// 3. The byte +272 is 0, because only the constructor writes it. Thus slot 86 of g (`DCM2_g_node::fix`,
    ///    0x5f74f0, [`Self::fix_by_lock`]), and the fixed count of the global data (+0) increases by 1.
    fn lock_whole(&mut self, r: Id<RNode>) {
        let g = self.r_nodes[r].g_node;
        if self.g_nodes[g].fixed.0 <= 1 {
            return;
        }
        assert!(
            !self.is_external_equal_dist(g),
            "the internal r node of DCM2_lock_r_node::lock_whole (0x941fd0) of a size comes with task C.1ez"
        );
        if let Some(lock) = &mut self.r_nodes[r].lock {
            lock.fixing = true;
        }
        self.fix_by_lock(g);
        let p = self.partition_of_r(r);
        self.partitions[p].global_data.fixed += 1;
    }

    /// `DCM2_g_node::fix()` (slot 86, 0x5f74f0) of a geometry node that a lock fixes. O(b) in the radius bonds of
    /// the node, for `fixing_by_lock`.
    ///
    /// The first test of `fix` is true, because `fixing_by_lock(true)` is true: the byte +252 of the lock is set.
    /// Thus `fix` takes the short path. A fixed node becomes free (2), and each other node becomes fixed (0). Then slot
    /// 93 (`update_unmovable_status`, [`Self::update_unmovable_status_for`]), which acts only for a set and for a member
    /// of a set. `now_fixed` changes only the deduce tables (task B.6). The short path sends no status callback.
    fn fix_by_lock(&mut self, g: Id<GNode>) {
        let state = if self.g_nodes[g].fixed == FixedState::FIXED {
            FixedState::FREE
        } else {
            FixedState::FIXED
        };
        self.set_fixed_state(g, state, 0);
    }

    /// `DCM2_lock_r_node::lock_centre()` (0x942160). O(1).
    ///
    /// A fixed geometry node g (+140 is 0) and a set (the type bits 0x4000380) make nothing. Else:
    ///
    /// 1. `DCM2_new_internal_point(g, depth of g, unknown list)` (0x662d10): the internal point F at the centre of g
    ///    ([`Self::new_internal_point`]). Slot 86 of F (`DCM2_g_node::fix`, 0x5f74f0) writes the fixed state 0. Then
    ///    the fixed count (global data +0) increases by 1.
    /// 2. `make_constraint(g, F, CONCENTRIC, +144, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` (0x5f0ff0) goes to +256.
    ///    The `set_alignment` of its slot 51 does nothing for a CONCENTRIC.
    /// 3. Slot 51 of the CONCENTRIC again, `initialise(false, true, false)`: [`Self::initialise_d_node_with`].
    /// 4. Bit 21 of +296 ([`D_LOCK_CONSTRAINT`]).
    ///
    /// Different from `lock_direction`, `lock_centre` makes no constraint loop and does not change the flags of the
    /// dimension data.
    ///
    /// # Panics
    ///
    /// As [`Self::make_constraint`].
    fn lock_centre(&mut self, r: Id<RNode>) {
        let g = self.r_nodes[r].g_node;
        if self.g_nodes[g].fixed == FixedState::FIXED || self.geometry(g).type_bit & SET_BITS != 0 {
            return;
        }
        let p = self.partition_of_r(r);
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let depth = self.g_nodes[g].depth;
        let point = self.new_internal_point(g, depth, unknown);
        self.set_fixed_state(point, FixedState::FIXED, 0);
        self.partitions[p].global_data.fixed += 1;
        let d = self.make_constraint(g, point, ConstraintKind::CONCENTRIC, list);
        if let Some(lock) = &mut self.r_nodes[r].lock {
            lock.constraint = Some(d);
        }
        self.initialise_d_node_with(d, Some(false));
        self.d_nodes[d].flags |= D_LOCK_CONSTRAINT;
    }

    /// `DCM2_lock_r_node::lock_direction()` (0x942240). O(1), or O(m) for a set of m members.
    ///
    /// A fixed geometry (+140 is 0) makes nothing. Else, with the line L of the lock (a set gives its line of
    /// [`Self::lock_line_of_set`]):
    ///
    /// 1. d = slot 172 (`direction(true, true)`) and v = slot 169 (`value(true)`) of the geometry of L, in the present
    ///    view. Then v·0.2342465465 (`D3U_vec2::operator*`).
    /// 2. `DCM2_new_internal_line(d, v·0.2342465465, depth of L, unknown list)` (0x662a70): the internal line F
    ///    ([`Self::new_internal_line`]). Slot 86 of F (`DCM2_g_node::fix`, 0x5f74f0) writes the fixed state 0. Then
    ///    the fixed count (global data +0) increases by 1.
    /// 3. `make_constraint(L, F, PARALLEL, +144, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` (0x5f0ff0) goes to +256. Its
    ///    slot 51 runs `set_alignment` after the activate ([`Self::make_constraint`] and [`Self::set_alignment`]).
    /// 4. Slot 51 of the PARALLEL again, `initialise(false, true, false)`: [`Self::initialise_d_node_with`].
    /// 5. Bit 21 of +296 ([`D_LOCK_CONSTRAINT`]), and the bits 0xD0 of the dimension data +120: `MEASURED_SIDE`,
    ///    `ALIGNMENT_SPECIFIED`, and `ALIGNMENT_LOCKED`.
    /// 6. `collect_constraint_loops(0)` (0x316130). If it is true, a `DCM2_constraint_loop(lock, "lock_direction")`
    ///    with the PARALLEL goes into the loop list of the partition: [`super::plan::PlanState::lock_loops`].
    ///
    /// The g node constructor of F gets the object `DCM2_int_geometry_base` (vtable 0xd969c0) at +336. Its slots
    /// (`update_geometry` 0x661600 is empty, `ig_dir_dist_line` and `ig_normal_line` give null) have no state, thus the
    /// port keeps no object.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::lock_line_of_set`].
    fn lock_direction(&mut self, r: Id<RNode>) {
        let mut line = self.r_nodes[r].g_node;
        if self.g_nodes[line].fixed == FixedState::FIXED {
            return;
        }
        if self.geometry(line).type_bit & SET_BITS != 0 {
            line = self.lock_line_of_set(line);
        }
        let p = self.partition_of_r(r);
        let view = self.bond_globals().view;
        let source = self.bond_geometry(line);
        let direction = source.direction(&view);
        let value = source.value(&view);
        let point = Vec2::new(value.x * LOCK_DIRECTION_FACTOR, value.y * LOCK_DIRECTION_FACTOR);
        let (unknown, list) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let depth = self.g_nodes[line].depth;
        let fixed = self.new_internal_line(direction, point, depth, unknown);
        self.set_fixed_state(fixed, FixedState::FIXED, 0);
        self.partitions[p].global_data.fixed += 1;
        let d = self.make_constraint(line, fixed, ConstraintKind::PARALLEL, list);
        self.set_alignment(d);
        if let Some(lock) = &mut self.r_nodes[r].lock {
            lock.constraint = Some(d);
        }
        self.initialise_d_node_with(d, Some(false));
        self.d_nodes[d].flags |= D_LOCK_CONSTRAINT;
        self.d_nodes[d].data.flags |= flags::MEASURED_SIDE | flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED;
        if self.collect_constraint_loops(p, 0) {
            self.partitions[p].plan.lock_loops.push(d);
        }
    }

    /// The line of the lock of the set `set` in `lock_direction` (0x942240, decompiled lines 47 thru 85). O(m) in the
    /// members.
    ///
    /// 1. The set is slot 228 of the g node, the node itself for a set g node. An anisotropically scalable set (slot
    ///    117) gives its direction u (slot 172) to the search. Each other set searches with no direction, and u is
    ///    (1, 0).
    /// 2. `DCM2_set_g_node::find_line(u or null, relative)` (0x9608d0): the first member from the head of the member
    ///    list that is a line (the type 1), is not fixed (+140 is not 0), and with u has |u × d| not more than the
    ///    relative resolution (d the direction of the member).
    /// 3. With no such member: P is `find_position` (0x960a40), the sum of slot 169 (`value(true)`) of each member,
    ///    in the sequence of the list, divided by the number of members (`D3U_vec2::operator/=`). Then
    ///    `DCM2_new_internal_line(u, P, depth of the set, member list)` (0x662a70) at the head of the member list.
    ///
    /// # Panics
    ///
    /// For a set node with no member list, and for the direction of an anisotropically scalable set with no cache in
    /// a transform state that is not 0 (task B.4).
    fn lock_line_of_set(&mut self, set: Id<GNode>) -> Id<GNode> {
        let Some(members) = self.g_nodes[set].app_set.as_ref().map(|data| data.members) else {
            panic!("lock_direction (0x942240) of a set node with no member list comes with task B.4");
        };
        let kind = super::set_node::SetKind::of(self.geometry(set).kind);
        let view = self.bond_globals().view;
        // Slot 172 (`direction(true, true)`) of an anisotropically scalable set is slot 77 or 78 with `(true, true)`.
        let direction = kind.is_some_and(super::set_node::SetKind::anisotropic).then(|| {
            let cached = self.g_nodes[set].app_set.as_deref().and_then(|d| d.direction);
            let Some(d) = cached else {
                assert!(
                    view.state.0 == 0,
                    "external_aniso_scal_set_dir (0x5bb850) in a transform state in lock_direction (0x942240) comes \
                     with task B.4"
                );
                return self.aniso_set_direction(set, true);
            };
            if view.state.0 == 0 {
                return d;
            }
            // 0x273e70 and 0x272fb0 with `transformed`: (c, s) of the transform of the set (`DCM2_geometry::
            // transform`), x' = s·y + c·x and y' = c·y + (−s)·x, with no test of the identity.
            // A set has no value, thus `bond_geometry` of the set stops here (the `matrix` seeds 4182 and 3685, the set
            // 16 of 4182 in its second evaluate). The read of the slot with no bond geometry,
            // `self.geometry(set).slots.read(view.state, view.angular, view.epsilon)`, takes both sessions further.
            // Then 4182 stops at `analyse_set_symmetry` (0x4e56e0), but 3685 differs before its later stop
            // (`analyse_set_bond`, 0x4e5e2f): `mark_misc_unresolvable_case_9` of `DCM2_mark_miscellaneous_unresolvable`
            // (0x6b3b90) has no port, and its `DCM2_st_same_circle_line_tangent_side` (0xa88490) reads the part child
            // line 16 two times more (`circle_near_point`, 0x5cdca0). Measured with `gdb` (task C.1qc). Thus the read
            // waits for the port of that case.
            let t = self.bond_geometry(set).transform(&view);
            Vec2::new(t.s * d.y + t.c * d.x, t.c * d.y + (-t.s) * d.x)
        });
        let tolerance = self.globals.resolutions.relative;
        let list = nodes_of(&self.g_nodes, &self.g_lists, members);
        if let Some(&found) = list.iter().find(|&&m| {
            self.geometry(m).kind == GeometryKind::LINE
                && self.g_nodes[m].fixed != FixedState::FIXED
                && direction.is_none_or(|u| {
                    let v = self.bond_geometry(m).direction(&view);
                    crate::branch::jbe(u.cross(v).abs(), tolerance)
                })
        }) {
            return found;
        }
        let mut position = Vec2::ZERO;
        for &m in &list {
            position = position + self.bond_geometry(m).value(&view);
        }
        if !list.is_empty() {
            // `D3U_vec2::operator/=` (0xb5f150): `divpd` by the count.
            let n = f64::from(u32::try_from(list.len()).expect("a member count fits in a u32"));
            position = Vec2::new(position.x / n, position.y / n);
        }
        let p = self.partition_of(set);
        let unknown = self.partitions[p].unknown;
        let depth = self.g_nodes[set].depth;
        let line = self.new_internal_line(direction.unwrap_or(Vec2::new(1.0, 0.0)), position, depth, unknown);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(members), None);
        line
    }

    /// `DCM2_new_internal_line(direction, point, depth, U, global data, globals)` (0x662a70): an internal line with
    /// no application pointer. O(1).
    ///
    /// The `DCM2_line` constructor (0x5c9c10) gets the arguments in the opposite order: `DCM2_line(point, direction)`.
    /// The g node constructor (0x5e4ee0, a6 = 1) puts the line at the head of `U`, and `make_geometry_data` takes the
    /// geometry with the next creation number. Then `DCM2_g_node::initialise` (0x5fa9b0), the depth (+272), the object
    /// `DCM2_int_geometry_base` at +336 (no state in the port), and `store_in_cache` (no positions cache in the port).
    pub(crate) fn new_internal_line(
        &mut self,
        direction: Vec2,
        point: Vec2,
        depth: i32,
        unknown: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        self.assert_no_positions_cache("store_in_cache of new_internal_line");
        let mut geometry = Geometry::new(GeometryKind::LINE, AppPtr::NULL, true);
        geometry.internal = true;
        geometry.cached = Some(GeometryValue::Line { point, direction });
        let bonds = self.bond_lists.insert(NodeList::new());
        let line = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, line, Some(unknown), None);
        self.set_creation_number(line);
        let p = self.owner[&unknown];
        self.initialise_g_node(p, line);
        self.g_nodes[line].depth = depth;
        line
    }

    /// `DCM2_hr_node::passify()` (0x61e0d0): an active radius bond goes to the tail of its list, becomes passive (+52
    /// = 1), and the active count of the list (+16) decreases by 1. A passive bond does not change. O(1).
    pub(crate) fn passify_radius_bond(&mut self, h: Id<RadiusBond>) {
        if self.radius_bonds[h].passive {
            return;
        }
        move_to_tail(&mut self.radius_bonds, &mut self.radius_bond_lists, h);
        self.radius_bonds[h].passive = true;
        let g = self.radius_bonds[h].g_node;
        self.g_nodes[g].radius_bond_counts.0[0] -= 1;
    }

    /// `DCM2_ap_node::activate()` (0x61dab0) of a radius bond: a passive bond (+52 = 1) goes to the head of its list,
    /// becomes active, and the active count of the list (+16) increases by 1. An active bond does not change. O(1).
    pub(crate) fn activate_radius_bond(&mut self, h: Id<RadiusBond>) {
        if !self.radius_bonds[h].passive {
            return;
        }
        move_to_head(&mut self.radius_bonds, &mut self.radius_bond_lists, h);
        self.radius_bonds[h].passive = false;
        let g = self.radius_bonds[h].g_node;
        self.g_nodes[g].radius_bond_counts.0[0] += 1;
    }

    /// `DCM2_r_node_list::clean_up()` on the radius list (+160): slot 37 of each r node from the head. A lock r node
    /// gets [`Self::clean_up_lock_r_node`]. Each other r node (`DCM2_r_node::clean_up`, 0x943a10, also the slot 37 of
    /// the renormalise, directed, internal pattern value, and internal arc length r nodes) gets only the move of its
    /// radius bond back to its geometry node ([`Self::clean_up_radius_bond`]). Also the loop list clean-up
    /// (`DCM2_constraint_loop_list::clean_up`, decompiled line 45 of 0x640850) for the loops of the locks. O(n) in the r
    /// nodes.
    /// Slot 37 of a `DCM2_conic_circular_r_node` (0x943a40) is [`Self::clean_up_conic_circular_r_node`].
    pub(crate) fn clean_up_lock_r_nodes(&mut self, p: Id<Partition>) {
        self.partitions[p].plan.lock_loops.clear();
        self.partitions[p].plan.zero_triangle_loops.clear();
        self.partitions[p].plan.circle_on_line_loops.clear();
        self.partitions[p].plan.circle_on_line_make_loops.clear();
        self.partitions[p].plan.concentric_point_loops.clear();
        self.partitions[p].plan.identical_circle_loops.clear();
        self.partitions[p].plan.identical_ellipse_loops.clear();
        self.partitions[p].plan.copy_bond_loops.clear();
        self.partitions[p].plan.symmetry_ladder_loops.clear();
        self.partitions[p].plan.zero_diamond_loops.clear();
        self.partitions[p].plan.pseudo_fixed_line_loops.clear();
        self.partitions[p].plan.implied_coincidence_loops.clear();
        self.partitions[p].plan.zero_equal_distance_loops.clear();
        self.partitions[p].plan.repeating_symmetric_loops.clear();
        self.partitions[p].plan.symmetry_identical_loops.clear();
        self.partitions[p].plan.symmetry_star_loops.clear();
        self.partitions[p].plan.zero_radius_loops.clear();
        self.partitions[p].plan.half_hotdog_loops.clear();
        self.partitions[p].plan.circle_case_9_loops.clear();
        self.partitions[p].plan.self_symmetric_circle_loops.clear();
        self.partitions[p].plan.rigid_radii_loops.clear();
        self.partitions[p].plan.zero_radius_circle_loops.clear();
        self.partitions[p].plan.rigid_radius_loops.clear();
        self.partitions[p].plan.ed_case_14_loops.clear();
        self.partitions[p].plan.circle_symmetry_loops.clear();
        self.partitions[p].plan.closed_circular_angle_loops.clear();
        self.partitions[p].plan.collapse_loops.clear();
        self.partitions[p].plan.conic_control_loops.clear();
        self.partitions[p].plan.singular_loops.clear();
        self.partitions[p].plan.pattern_misc_loops.clear();
        let Some(radii) = self.partitions[p].radii else {
            return;
        };
        for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
            if self.r_nodes[r].lock.is_some() {
                self.clean_up_lock_r_node(r);
            } else if self.r_nodes[r].conic_circular.is_some() {
                self.clean_up_conic_circular_r_node(r);
            } else {
                self.clean_up_radius_bond(r);
            }
        }
    }

    /// `DCM2_conic_circular_r_node::clean_up()` (slot 37, 0x943a40). O(1).
    ///
    /// 1. The two pointers +256 (the e node) and +264 (the MIDPOINT d node) become null. The internal nodes are gone:
    ///    the step 2 of `clean_up_nodes` erased the system lists.
    /// 2. `set_circular(false)` (0x30d730) of the conic of the node of the list of the radius bond (+120): the byte
    ///    +25 of the curve of "app-con".
    /// 3. `DCM2_v_node::clean_up` has no state in the port. If the radius bond is not on the list of the geometry node
    ///    (+240), `DCM2_hr_node::move_to_g_node` moves it there ([`Self::clean_up_radius_bond`]).
    pub(crate) fn clean_up_conic_circular_r_node(&mut self, r: Id<RNode>) {
        self.r_nodes[r].conic_circular = Some(super::nodes::ConicCircular::default());
        let g = self.radius_bond_owner(r);
        self.conic_mut(g).app.curve.set_circular(false);
        self.clean_up_radius_bond(r);
    }

    /// `DCM2_lock_r_node::clean_up()` (slot 37, 0x943aa0). O(1).
    ///
    /// 1. With the byte +252 (`fixing`, from `lock_whole`): the byte +272 is 0 (only the constructor writes it), thus
    ///    slot 86 of the geometry node ([`Self::fix_by_lock`]) releases the node, and then +252 = 0. The other
    ///    branch, slot 91 (`freeze(false)`) and the bit 31 of +488 cleared, does not occur.
    /// 2. The two pointers +256 and +264 become null. The internal nodes are gone: the step 2 of `clean_up_nodes`
    ///    erased the system lists, and its step 5 erases the internal line or point.
    /// 3. `DCM2_v_node::clean_up` has no state in the port. If the radius bond is not on the list of the geometry node
    ///    (+240), `DCM2_hr_node::move_to_g_node` moves it there ([`Self::clean_up_radius_bond`]).
    ///
    /// # Panics
    ///
    /// As [`Self::fix_by_lock`].
    pub(crate) fn clean_up_lock_r_node(&mut self, r: Id<RNode>) {
        let lock = self.r_nodes[r].lock.expect("clean_up (0x943aa0) needs a lock r node");
        if lock.fixing {
            let g = self.r_nodes[r].g_node;
            self.fix_by_lock(g);
        }
        if let Some(lock) = &mut self.r_nodes[r].lock {
            lock.fixing = false;
            lock.constraint = None;
            lock.internal = None;
        }
        self.clean_up_radius_bond(r);
    }

    /// `DCM2_lock_r_node::set_output_status(s, flagged)` (slot 43, 0x93eb40). O(b) in the radius bonds of the
    /// geometry node, for `fixing_by_lock`.
    ///
    /// Each step below is `DCM2_v_node::set_output_status` (0xb854d0): the public status +216 becomes the worse of
    /// +216 and the value ([`worse_d_node_status`]).
    ///
    /// 1. With an internal r node (+264): its `dcm_status`, and no other step. `lock_whole` makes no internal r node
    ///    (refer to [`Self::lock_whole`]), thus this step does not occur.
    /// 2. Else `s`. Then, with an internal constraint (+256): the public status of the constraint (its +216).
    /// 3. Else, with g the geometry node of the radius bond (+120): if g is not fixed (+140 is not 0), `D_UNKNOWN`
    ///    (0), then the test of step 5. The disassembly reads +140 again after the call (0x93ebe5).
    /// 4. A fixed g that no lock fixes (`DCM2_g_node::fixing_by_lock(true)`, 0x5e5670, [`Self::fixing_by_lock`]):
    ///    `D_BETWEEN_FIXED` (1).
    /// 5. Else, if g is not resolved (`DCM2_s_node::resolved`, 0x9d6ff0: the status of the state is 6 thru 15):
    ///    `D_OVER_DEFINED` (3).
    ///
    /// Measured with `gdb` in the generated CAD model 1692 (the step 26, `evaluate`): a lock direction (type 34) of a
    /// fixed line (+140 is 0, +256 is null) gets `s` = 11 with +216 = 0, and then +216 = 1.
    pub(crate) fn set_lock_output_status(&mut self, r: Id<RNode>, s: i32) {
        let lock = self.r_nodes[r]
            .lock
            .expect("set_output_status (0x93eb40) needs a lock r node");
        if let Some(internal) = lock.internal {
            let k = super::edit::status_slot(self.globals.apply_state.0);
            let status = crate::model::status::d_node_status_of(self.r_nodes[internal].s_status[k]);
            self.keep_worse_r_status(r, status);
            return;
        }
        self.keep_worse_r_status(r, s);
        if let Some(d) = lock.constraint {
            self.keep_worse_r_status(r, self.d_nodes[d].status);
            return;
        }
        // The g node of the list of the radius bond (`*(*(r +120) +8) +24`), not the node +240.
        let g = self.radius_bond_owner(r);
        let mut test_resolved = false;
        if self.g_nodes[g].fixed != FixedState::FIXED {
            self.keep_worse_r_status(r, D_UNKNOWN);
            test_resolved = self.g_nodes[g].fixed != FixedState::FIXED;
        }
        if !test_resolved && !self.fixing_by_lock(g) {
            self.keep_worse_r_status(r, D_BETWEEN_FIXED);
            return;
        }
        if !self.g_resolved(g) {
            self.keep_worse_r_status(r, D_OVER_DEFINED);
        }
    }

    /// `DCM2_v_node::set_output_status(s, flagged)` (0xb854d0) of the r node `r`: +216 becomes the worse of +216 and
    /// `s`. O(1).
    fn keep_worse_r_status(&mut self, r: Id<RNode>, s: i32) {
        let node = &mut self.r_nodes[r];
        node.status = worse_d_node_status(node.status, s);
    }

    /// `DCM2_g_node::has_lock_whole_rnode(true)` (0x5e5850): `true` if an r node of the radius bonds (g node +176,
    /// active and passive) is a lock r node (slot 153, `lock_r_node`, is not null) of the type 32
    /// (`DCM_LOCK_WHOLE`). The owner list of a partition has no chain node (slot 10), thus the search stops there.
    /// O(b) in the radius bonds.
    #[must_use]
    pub fn has_lock_whole_rnode(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].radius_bonds.is_some_and(|list| {
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .any(|h| {
                    let r = &self.r_nodes[self.radius_bonds[h].r_node];
                    r.lock.is_some() && r.kind == ConstraintKind::LOCK_WHOLE
                })
        })
    }

    /// `DCM2_s_node::resolved()` (0x9d6ff0) of a g node: the status of the state is 6 thru 15. O(1).
    pub(crate) fn g_resolved(&self, g: Id<GNode>) -> bool {
        (6..=15).contains(&self.g_status(g))
    }

    /// The last step of `process_statuses` (0x6480f0, notes section 118.2): if the lock counter of the global data
    /// (+196) is not 0, `DCM2_lock_r_node::process_status` (0x942b60) of each lock r node of the radius list (+160),
    /// from the head ([`Self::process_lock_status`]). O(n·b) in the r nodes and the radius bonds of their geometry
    /// nodes.
    pub(crate) fn process_lock_statuses(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.locks == 0 {
            return;
        }
        let Some(radii) = self.partitions[p].radii else {
            return;
        };
        for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
            if self.r_nodes[r].lock.is_some() {
                self.process_lock_status(r);
            }
        }
    }

    /// `DCM2_lock_r_node::process_status()` (0x942b60). O(b) in the radius bonds of the geometry node.
    ///
    /// A lock with an internal constraint (+256) does not change. Else, with g the geometry node of the radius bond
    /// (+120):
    ///
    /// 1. A `DCM_LOCK_WHOLE` (+236 is 32) of a g that is not fixed (+140 is not 0) calls `fixing_by_lock(true)` and
    ///    ignores the result. Each other lock continues only if `fixing_by_lock(true)` is `true`.
    /// 2. The internal status S of g (`DCM2_s_node::status`) selects the new internal status of the lock: 0 thru 5
    ///    give 3 for a `DCM_LOCK_WHOLE` and 10 for the other types, 6 thru 9 give S, 10 gives 10, and 11 thru 16 give
    ///    11. Slot 29 of the lock (`DCM2_r_node::set_status`, 0x942a30) is `DCM2_s_node::set_status(st, false)`: a
    ///    write into the slot of the state (no value is 2, `NOT_RESOLVABLE`). Other values of S give no write.
    /// 3. Slot 44 (`DCM2_v_node::set_foutput_status`, 0xb853e0, read in the vtable 0xe11670): +216 becomes
    ///    `dcm_status()` (0xb86180) of the lock.
    ///
    /// Measured with `gdb` in the generated CAD model 1692: a lock direction of a fixed line, with no lock that fixes
    /// the line, does not change (+216 stays 1).
    fn process_lock_status(&mut self, r: Id<RNode>) {
        let lock = self.r_nodes[r]
            .lock
            .expect("process_status (0x942b60) needs a lock r node");
        if lock.constraint.is_some() {
            return;
        }
        // The g node of the list of the radius bond (`*(*(r +120) +8) +24`), not the node +240.
        let g = self.radius_bond_owner(r);
        let whole = self.r_nodes[r].kind == ConstraintKind::LOCK_WHOLE;
        if self.g_nodes[g].fixed != FixedState::FIXED && whole {
            let _ = self.fixing_by_lock(g);
        } else if !self.fixing_by_lock(g) {
            return;
        }
        let status = match self.g_status(g) {
            0..=5 if whole => Some(3),
            0..=5 => Some(10),
            s @ 6..=9 => Some(s),
            10 => Some(10),
            11..=16 => Some(11),
            _ => None,
        };
        let k = super::edit::status_slot(self.globals.apply_state.0);
        if let Some(status) = status {
            self.r_nodes[r].s_status[k] = status;
        }
        let node = &mut self.r_nodes[r];
        node.status = crate::model::status::d_node_status_of(node.s_status[k]);
    }

    /// `DCM2_lock_r_node::satisfied(option, a2, a3)` (slot 107, 0x93df60): slot 107 of the internal constraint
    /// (+256) with the same arguments, or `true` with no internal constraint. O(1).
    #[must_use]
    pub fn lock_satisfied(&self, r: Id<RNode>) -> bool {
        let lock = self.r_nodes[r].lock.expect("satisfied (0x93df60) needs a lock r node");
        lock.constraint.is_none_or(|d: Id<DNode>| self.d_node_satisfied(d))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::nodes::LockData;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    /// A system with the free line 1 through (0.1, −0.05) with the direction (1, 0), the free point 2, and the lock
    /// direction 10 on the line.
    fn system() -> (System<TestApp>, Id<GNode>, Id<RNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.1, -0.05], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.dimensions.insert(10, (DType::LockDirection, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let line = s.add_g(AppPtr::from_addr(1)).expect("a line");
        s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.app.take_log();
        let r = s.add_r(AppPtr::from_addr(10), line).expect("a lock");
        (s, line, r)
    }

    #[test]
    fn the_locks_initialise_after_the_walk_and_each_stack_from_its_last_push() {
        let (direction, whole, centre) = (
            Some(ConstraintKind::LOCK_DIRECTION),
            Some(ConstraintKind::LOCK_WHOLE),
            Some(ConstraintKind::LOCK_CENTRE),
        );
        let nodes = [
            (1, None),
            (2, direction),
            (3, whole),
            (4, None),
            (5, centre),
            (6, whole),
            (7, direction),
        ];
        assert_eq!(r_node_initialise_sequence(&nodes), [1, 4, 6, 3, 7, 5, 2]);
        assert!(r_node_initialise_sequence::<i32>(&[]).is_empty());
    }

    #[test]
    fn two_lock_directions_put_the_internal_line_of_the_first_lock_at_the_head() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.1, -0.05], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([1.9, 0.15], [0.0, 1.0]));
        app.dimensions.insert(10, (DType::LockDirection, 0.0));
        app.dimensions.insert(11, (DType::LockDirection, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let a = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let b = s.add_g(AppPtr::from_addr(2)).expect("a line");
        s.add_r(AppPtr::from_addr(10), a).expect("a lock");
        s.add_r(AppPtr::from_addr(11), b).expect("a lock");
        let main = s.main;
        let radii = s.partitions[main].radii.expect("a radius list");
        let locks = nodes_of(&s.r_nodes, &s.r_lists, radii);
        let [first, second] = locks[..] else {
            panic!("two locks")
        };
        let before = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        s.initialise_nodes(main, false);
        // The internal line of a lock is the second end of the PARALLEL of the lock.
        let internal = |s: &System<TestApp>, r: Id<RNode>| {
            let d = s.r_nodes[r].lock.and_then(|l| l.constraint).expect("a constraint");
            let [h1, h2] = s.d_nodes[d].bonds;
            assert_eq!(s.bonds[h1].g_node, s.r_nodes[r].g_node);
            s.bonds[h2].g_node
        };
        let (fa, fb) = (internal(&s, first), internal(&s, second));
        // Measured with `gdb` in `vt_rectangle_sides` after `DCM2_r_node_list::initialise` (0x6405d8): the radius
        // list (lock of 13, lock of 21) gives the unknown list (internal line of 13, internal line of 21, then the
        // list before the initialise). The lock of the second line makes its internal line first.
        let after = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        assert_eq!(after[..2], [fa, fb]);
        assert_eq!(after[2..], before[..]);
        assert!(s.geometry(fb).creation_number < s.geometry(fa).creation_number);
    }

    #[test]
    fn the_factor_is_the_double_of_the_library() {
        assert_eq!(LOCK_DIRECTION_FACTOR, 0.234_246_546_5);
    }

    #[test]
    fn add_r_makes_a_lock_r_node_with_one_callback() {
        let (s, line, r) = system();
        assert_eq!(s.app.take_log(), ["dimension_type(10)"]);
        let node = &s.r_nodes[r];
        assert_eq!(node.lock, Some(LockData::default()));
        assert!(!node.fixing());
        assert_eq!(node.data.flags & flags::READ_RIGIDITY, 0);
        assert_eq!(s.g_nodes[line].radius_bond_counts.0, [1, 1]);
        assert_eq!(s.g_nodes[line].app_r_nodes, [r]);
    }

    #[test]
    fn the_initialise_makes_a_fixed_internal_line_and_a_parallel() {
        let (mut s, line, r) = system();
        let p = s.partition_of_r(r);
        s.initialise_lock_r_node(r);
        let d = s.r_nodes[r].lock.and_then(|l| l.constraint).expect("a constraint");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PARALLEL);
        assert_eq!(s.d_nodes[d].flags & D_LOCK_CONSTRAINT, D_LOCK_CONSTRAINT);
        assert_eq!(s.d_nodes[d].data.flags & 0xD0, 0xD0);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert_eq!(s.bonds[h1].g_node, line);
        let fixed = s.bonds[h2].g_node;
        assert_eq!(s.g_nodes[fixed].fixed, FixedState::FIXED);
        assert!(s.geometry(fixed).internal && s.geometry(fixed).app.is_null());
        // Measured with `gdb` at 0x662a70 in `x2_comsol_model3` (the line 13 has the same point): the bits of the
        // two arguments of `DCM2_new_internal_line`.
        assert_eq!(
            s.geometry(fixed).cached,
            Some(GeometryValue::Line {
                point: Vec2::new(
                    f64::from_bits(0x3f97_fca1_f691_3fa4),
                    f64::from_bits(0xbf87_fca1_f691_3fa4)
                ),
                direction: Vec2::new(1.0, 0.0),
            })
        );
        // The internal line is at the head of the unknown list.
        let unknown = s.partitions[p].unknown;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, unknown)[0], fixed);
        let list = s.partitions[p].system_dimensions;
        assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, list), [d]);
        // The radius bond is passive, the status is REDUNDANT, and the counters change.
        assert_eq!(s.g_nodes[line].radius_bond_counts.0, [0, 1]);
        assert!(s.radius_bonds[s.r_nodes[r].bond].passive);
        assert_eq!(s.r_nodes[r].s_status[0], REDUNDANT);
        let data = &s.partitions[p].global_data;
        assert_eq!((data.locks, data.fixed, data.parallels), (1, 1, 2));
        // The second initialise activates the bond, and the lock does not change again.
        s.initialise_lock_r_node(r);
        assert_eq!(s.g_nodes[line].radius_bond_counts.0, [1, 1]);
        assert_eq!(s.r_nodes[r].lock.and_then(|l| l.constraint), Some(d));
        assert_eq!(s.r_nodes[r].s_status[0], 1);
    }

    #[test]
    fn a_fixed_line_gets_no_internal_line_but_a_passive_bond() {
        let (mut s, line, r) = system();
        s.fix(line);
        s.initialise_lock_r_node(r);
        assert_eq!(s.r_nodes[r].lock, Some(LockData::default()));
        assert_eq!(s.g_nodes[line].radius_bond_counts.0, [0, 1]);
        assert_eq!(s.r_nodes[r].s_status[0], REDUNDANT);
    }

    #[test]
    fn a_lock_of_a_fixed_line_is_between_fixed_and_its_process_status_does_not_change_it() {
        let (mut s, line, r) = system();
        s.fix(line);
        s.initialise_lock_r_node(r);
        // Measured with `gdb` in the generated CAD model 1692: `s` = 11 and +216 = 0 give +216 = 1.
        s.set_lock_output_status(r, 11);
        assert_eq!(s.r_nodes[r].status, D_BETWEEN_FIXED);
        let p = s.partition_of_r(r);
        let before = s.r_nodes[r].s_status;
        s.process_lock_statuses(p);
        assert_eq!(s.r_nodes[r].status, D_BETWEEN_FIXED);
        assert_eq!(s.r_nodes[r].s_status, before);
    }

    #[test]
    fn a_lock_of_a_free_line_with_no_constraint_tests_the_resolve_of_the_line() {
        let (mut s, line, r) = system();
        // No initialise: the lock has no internal constraint, and the line is free and not resolved.
        s.set_lock_output_status(r, 11);
        let expected = worse_d_node_status(
            worse_d_node_status(worse_d_node_status(0, 11), D_UNKNOWN),
            D_OVER_DEFINED,
        );
        assert_eq!(s.r_nodes[r].status, expected);
        // A resolved line gives no D_OVER_DEFINED.
        s.r_nodes[r].status = 0;
        s.set_g_status(line, 8);
        s.set_lock_output_status(r, 11);
        assert_eq!(
            s.r_nodes[r].status,
            worse_d_node_status(worse_d_node_status(0, 11), D_UNKNOWN)
        );
    }

    #[test]
    fn the_output_status_is_the_worse_of_the_lock_and_its_parallel() {
        let (mut s, _, r) = system();
        s.initialise_lock_r_node(r);
        let d = s.r_nodes[r].lock.and_then(|l| l.constraint).expect("a constraint");
        s.d_nodes[d].status = 3;
        s.set_lock_output_status(r, 11);
        assert_eq!(s.r_nodes[r].status, worse_d_node_status(worse_d_node_status(0, 11), 3));
    }

    #[test]
    fn the_clean_up_removes_the_pointers() {
        let (mut s, _, r) = system();
        s.initialise_lock_r_node(r);
        let p = s.partition_of_r(r);
        // A lock with its internal constraint passes `process_status`.
        s.process_lock_statuses(p);
        s.clean_up_lock_r_nodes(p);
        assert_eq!(s.r_nodes[r].lock, Some(LockData::default()));
        assert!(s.partitions[p].plan.lock_loops.is_empty());
    }

    #[test]
    fn the_lock_whole_fixes_the_line_and_the_clean_up_releases_it() {
        let (mut s, line, r) = system();
        // A lock direction is not a lock whole.
        assert!(!s.has_lock_whole_rnode(line));
        s.r_nodes[r].kind = ConstraintKind::LOCK_WHOLE;
        let p = s.partition_of_r(r);
        s.app.take_log();
        s.initialise_lock_r_node(r);
        // The short path of the fix sends no status callback. Measured with `gdb` in the wide model of the seed 4335:
        // `lock_whole` (0x941fd0) changes +140 from 2 to 0, +252 from 0 to 1, and the fixed count from 0 to 1, and +264
        // stays null. `clean_up` (0x943aa0) changes +140 from 0 to 2 and +252 from 1 to 0.
        assert!(s.app.take_log().is_empty());
        let lock = s.r_nodes[r].lock.expect("a lock");
        assert!(lock.fixing && lock.constraint.is_none() && lock.internal.is_none());
        assert_eq!(s.g_nodes[line].fixed, FixedState::FIXED);
        assert!(s.fixing_by_lock(line) && s.has_lock_whole_rnode(line));
        assert_eq!(s.partitions[p].global_data.fixed, 1);
        assert!(s.radius_bonds[s.r_nodes[r].bond].passive);
        assert_eq!(s.r_nodes[r].s_status[0], REDUNDANT);
        // The second initialise finds a fixed line: the count does not change.
        s.initialise_lock_r_node(r);
        assert_eq!(s.partitions[p].global_data.fixed, 1);
        s.clean_up_lock_r_nodes(p);
        assert_eq!(s.g_nodes[line].fixed, FixedState::FREE);
        assert_eq!(s.r_nodes[r].lock, Some(LockData::default()));
        assert!(!s.fixing_by_lock(line) && s.has_lock_whole_rnode(line));
    }

    #[test]
    fn the_lock_whole_of_a_fixed_line_does_not_fix_it() {
        let (mut s, line, r) = system();
        s.r_nodes[r].kind = ConstraintKind::LOCK_WHOLE;
        s.fix(line);
        s.initialise_lock_r_node(r);
        assert!(!s.r_nodes[r].fixing());
        s.clean_up_lock_r_nodes(s.partition_of_r(r));
        assert_eq!(s.g_nodes[line].fixed, FixedState::FIXED);
    }

    #[test]
    fn the_lock_centre_makes_a_fixed_internal_point_and_a_concentric() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.5, -0.25], 2.0));
        app.dimensions.insert(10, (DType::LockCentre, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let circle = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(10), circle).expect("a lock");
        let p = s.partition_of_r(r);
        s.initialise_lock_r_node(r);
        let d = s.r_nodes[r].lock.and_then(|l| l.constraint).expect("a constraint");
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::CONCENTRIC);
        // Measured with `gdb` at the return of `lock_centre` (0x942160) in the wide model of the seed 4229: the type
        // +236 is 2, the flag word +296 is 0x200100, and the fixed count is 1.
        assert_eq!(s.d_nodes[d].flags, 0x20_0100);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert_eq!(s.bonds[h1].g_node, circle);
        let point = s.bonds[h2].g_node;
        assert_eq!(s.g_nodes[point].fixed, FixedState::FIXED);
        assert_eq!(
            s.geometry(point).cached,
            Some(GeometryValue::Point {
                position: Vec2::new(0.5, -0.25)
            })
        );
        assert_eq!(s.partitions[p].global_data.fixed, 1);
        assert!(!s.r_nodes[r].fixing());
        assert_eq!(s.r_nodes[r].s_status[0], REDUNDANT);
        s.clean_up_lock_r_nodes(p);
        assert_eq!(s.r_nodes[r].lock, Some(LockData::default()));
        assert_eq!(s.g_nodes[circle].fixed, FixedState::FREE);
    }

    #[test]
    fn the_parallel_of_the_lock_tests_its_alignment_and_gets_no_change_before_the_resolve() {
        let (mut s, line, r) = system();
        s.initialise_lock_r_node(r);
        let d = s.r_nodes[r].lock.and_then(|l| l.constraint).expect("a constraint");
        // Measured in `x2_comsol_model3`: the circle roots (+240, +244) of the PARALLEL are 1.
        assert_eq!(s.d_nodes[d].circle_roots, [1, 1]);
        assert!(s.pp_alignment_satisfied(d) && s.lock_satisfied(r));
        assert_eq!(s.constraint_solvability_state(d, 1), 4);
        assert_eq!(s.constraint_solvability_state(d, 2), 4);
        // The result 4 with a3 (0x6305b0): the two states are 4, thus the PARALLEL does not change.
        let p = s.partition_of_r(r);
        let list = s.partitions[p].system_dimensions;
        let before = s.d_nodes[d].s_status;
        assert!(!s.passify_unusable_dimensions(p, list, None, true));
        assert_eq!(s.d_nodes[d].s_status, before);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert!(!s.bonds[h1].passive && !s.bonds[h2].passive);
        // A line with the opposite direction does not agree with the locked alignment.
        s.geometry_mut(line).cached = Some(GeometryValue::Line {
            point: Vec2::new(0.1, -0.05),
            direction: Vec2::new(-1.0, 0.0),
        });
        assert!(!s.pp_alignment_satisfied(d));
    }

    #[test]
    fn a_perpendicular_tests_the_side_of_its_cross_product() {
        let (mut s, _, r) = system();
        s.initialise_lock_r_node(r);
        let d = s.r_nodes[r].lock.and_then(|l| l.constraint).expect("a constraint");
        s.d_nodes[d].kind = ConstraintKind::PERPENDICULAR;
        let fixed = s.bonds[s.d_nodes[d].bonds[1]].g_node;
        let to = |s: &mut System<TestApp>, x: f64, y: f64| {
            s.geometry_mut(fixed).cached = Some(GeometryValue::Line {
                point: Vec2::new(0.0, 0.0),
                direction: Vec2::new(x, y),
            });
        };
        // The line 1 has the direction (1, 0). The circle root 1 gives b = 0: the cross product must be more than A.
        to(&mut s, 0.0, 1.0);
        assert!(s.pp_alignment_satisfied(d));
        to(&mut s, 0.0, -1.0);
        assert!(!s.pp_alignment_satisfied(d));
        // The circle root 3 sets bit 1 of r − 1: A must be more than the cross product, then MEASURED_SIDE wants m >= A.
        s.d_nodes[d].circle_roots[1] = 3;
        assert!(!s.pp_alignment_satisfied(d));
    }

    #[test]
    fn the_radius_bond_moves_to_the_tail_and_back() {
        let (mut s, line, r) = system();
        let h = s.r_nodes[r].bond;
        s.passify_radius_bond(h);
        s.passify_radius_bond(h);
        assert_eq!(s.g_nodes[line].radius_bond_counts.0, [0, 1]);
        s.activate_radius_bond(h);
        s.activate_radius_bond(h);
        assert_eq!(s.g_nodes[line].radius_bond_counts.0, [1, 1]);
        assert!(!s.radius_bonds[h].passive);
    }
}
