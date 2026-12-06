//! The plan of a drag (task K.5, second part): `DCM2_idimension_system::prepare_drag` (0x436530), the drag data of a
//! g node, and the drag steps of `prepare_for_resolve` (0x64eaf0) and `resolve_geometries` (0x64f210) (notes
//! sections 72 and 103.4).
//!
//! A dragged point or line of the slice has no set and the drag type 0 (`DCM_DT_GENERAL`). The type 1
//! (`DCM_DT_TRANSLATION`) of a point takes the same path (refer to `System::general_drag`). Thus
//! `apply_drag` fixes the geometry (`set_fixed_state(0, 1)`), and the node becomes a root of the plan.
//! `unfix_drag_freedom` then releases the node after `resolve_more`. A point that the first `resolve_more` does not
//! resolve gets a point partner and a minimum DISTANCE in the last unfix. The compute puts the geometry at the target
//! transform (`set_drag_transform`, refer to `drag_compute`).
//!
//! A dragged line that the first `resolve_more` does not resolve gets a drag partner (refer to `drag_partner`). A
//! dragged circle gets a point partner (refer to `drag_circle`). The radius drag (type 2) of a circle gets an r node
//! (refer to `drag_radius`). A translated line or ellipse gets a translation-only line (refer to `drag_trans_only`),
//! and a dragged ellipse gets a point partner and, for a rotation, a rotating line (refer to `drag_ellipse`).

use std::collections::{HashMap, HashSet};

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::drag::Drag;
use super::drag_radius::{DRAG_RADIUS, G_DRAG_VALUE, drag_radius_type, dragging_radius};
use super::nodes::{DNode, FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::numeric::angular_freedoms;

/// `FORDER_DRAG`: `DCM2_idim_sys_manager::drag_list_order` (0x68ba00) reads it. The default is on.
const ORDER_DRAG: i32 = 10160;

/// The drag type 0 (`DCM_DT_GENERAL`): the drag moves the geometry with the full transform.
pub const DRAG_GENERAL: i32 = 0;
/// The drag type 1 (`DCM_DT_TRANSLATION`): COMSOL gives it for a point (`DragTranslation`, notes section 6.7).
pub const DRAG_TRANSLATION: i32 = 1;
/// The internal drag type 8 of `old_transform_and_evaluate` (0x439160): a circle with a transform and a radius value
/// more than the linear resolution. `dragging_radius` (0x42f270) is true for it.
pub const DRAG_OLD_RADIUS: i32 = 8;
/// The internal drag type 9 of `old_transform_and_evaluate` (0x439160): each other geometry. `apply_drag` (0x433fe0)
/// gives it the path of the type 0.
pub const DRAG_OLD_GENERAL: i32 = 9;

/// The drag status 3: `apply_drag` constrained the node.
pub const DRAG_APPLIED: i32 = 3;
/// The drag status 4: `apply_drag` did not constrain the node, because it cannot move.
pub const DRAG_NOT_APPLIED: i32 = 4;
/// The drag status 5: `reset_drag_status` and `reset_drag` write it before a compute.
pub const DRAG_RESET: i32 = 5;
/// The drag status 6: `set_drag_transform` gave the target transform to the node.
pub const DRAG_TRANSFORMED: i32 = 6;

/// The bit of the g node flag word +488 that `prepare_drag` sets when the drag transform is the identity.
pub const G_DRAG_IDENTITY: u32 = 0x100;

/// The type bits of the sets (`DCM2_set_g_node`).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The type bits of the offset curves (types 18 to 21).
const OFFSET_TYPE_BITS: u32 = 0xF0000;

/// The type bits of the circles (`DCM2_geometry::reset_inversion_flag_cache`, 0x663690).
const CIRCLE_TYPE_BITS: u32 = 0x404;

/// `DCM2_set_freedom_info` (0x20 bytes, the value of the hash table +1056 of `DCM2_dragged_geometry_analyser`) of
/// one set: the drags of the members of the set in one `prepare_for_resolve`. The set itself (+0) is the key.
#[derive(Clone, Copy, Debug, Default)]
struct SetFreedomInfo {
    /// The first position drag (+8)
    first: Option<Id<GNode>>,
    /// The second position drag, or the first dragged line (+16)
    second: Option<Id<GNode>>,
    /// The radius, scale, or offset distance drag (+24)
    value: Option<Id<GNode>>,
}

/// `DCM2_drag_data` (80 bytes at g node +328, constructor 0x42dcf0) for the slice.
///
/// The constructor writes the type 9, the status 0, 1 into the bytes +48 and +49, and zero into the other fields.
/// The port does not keep the byte +48, which has no known reader. `make_drag_partner` (0x432c20)
/// writes the drag partner (refer to `drag_partner`), `make_trans_only_line` (0x4325c0) writes the
/// translation-only line (+24, refer to `drag_trans_only`), and `make_rotating_line` (0x4322c0) writes the rotating
/// line of an ellipse (+40, refer to `drag_ellipse`). `DCM2_g_node::initialise` (0x5fa9b0) deletes the data.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DragData {
    /// The drag type (+0)
    pub kind: i32,
    /// The drag status (+4): `set_drag_status` (0x42de60) writes it, and `drag_status` (0x42dda0) reads it
    pub status: i32,
    /// The position of a point after `set_drag_transform` (+56): geometry slot 169, `value(true)`
    pub position: Vec2,
    /// The drag partner (+8): `DCM2_drag_data::set_partner` (0x42dd50) writes it, and `DCM2_g_node::drag_partner`
    /// (0x42de00) reads it
    pub partner: Option<Id<GNode>>,
    /// The splittable state (+16): `DCM2_g_node::set_splittable_state` (0x42de70) writes it. The reader is not known.
    pub splittable: i32,
    /// The byte +49: `DCM2_g_node::set_pos_only_allowed` (0x42de80) writes it, and `DCM2_g_node::pos_only_allowed`
    /// (0x42dde0) reads it. The constructor writes 1 (the word 0x101 at +48).
    pub pos_only_allowed: bool,
    /// The translation-only line (+24): `make_trans_only_line` (0x4325c0) writes it, and
    /// `DCM2_g_node::drag_trans_only_line` (0x42de20) reads it
    pub trans_only: Option<Id<GNode>>,
    /// The fixed set (+32): `make_trans_only_line` (0x4325c0) writes the result of `fixed_set(3, true)` there when
    /// that result is not null. The reader is not known.
    pub fixed_set: Option<Id<GNode>>,
    /// The rotating line (+40): `make_rotating_line` (0x4322c0) writes it, and `DCM2_g_node::drag_rotating_line`
    /// (0x42de40) reads it
    pub rotating: Option<Id<GNode>>,
    /// The minimum-distance configuration (+72) of the drag mode 2 of a last chance: `add_drag_partner` (0x66b6b0)
    /// and `change_drag_partner_bond` (0x66c490) write it, and the destructor of the last chance (0x676cf0) deletes
    /// it. The constructor writes null.
    pub md_config: Option<MdConfig>,
}

impl DragData {
    /// The data of the constructor (0x42dcf0).
    pub const NEW: Self = Self {
        kind: 9,
        status: 0,
        position: Vec2::ZERO,
        partner: None,
        splittable: 0,
        pos_only_allowed: true,
        trans_only: None,
        fixed_set: None,
        rotating: None,
        md_config: None,
    };
}

/// The 48-byte object at +72 of the drag data: the minimum-distance configuration of a dragged node in the drag mode 2
/// of a last chance (`add_drag_partner`, 0x66b6b0, and `change_drag_partner_bond`, 0x66c490). The two functions write
/// zero into each field first.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct MdConfig {
    /// The qword +0: the new fixed point of `add_drag_partner`, or the partner node of `change_drag_partner_bond`
    pub first: Option<Id<GNode>>,
    /// The qword +8: the dragged node of `add_drag_partner`, or the other end of the partner bond of
    /// `change_drag_partner_bond`
    pub second: Option<Id<GNode>>,
    /// The qword +16: the second new point (a circle, or the types 1 and 3 of the other end)
    pub third: Option<Id<GNode>>,
    /// The qword +24: the minimum d node
    pub minimum: Option<Id<DNode>>,
    /// The qword +32: the constraint of the second new point
    pub constraint: Option<Id<DNode>>,
    /// The dword +40: 1 a point to a new point, 2 a point to an existing point, 3 a line or an ellipse, 4 a circle
    pub kind: i32,
}

/// The drag arrays of a partition (+2552 thru +2584): `prepare_drag` (0x436530) makes them, and
/// `reset_drag_and_move_arrays` (0x437ef0) deletes them. The count (+2552) is the length of each vector.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DragArrays {
    /// The dragged g nodes (+2560)
    pub nodes: Vec<Id<GNode>>,
    /// The drag type of each node (+2568)
    pub types: Vec<i32>,
    /// The target transform of each node (+2576, 56 bytes each)
    pub transforms: Vec<Transform2d>,
    /// The drag value of each node (+2584), for example a radius
    pub values: Vec<f64>,
}

impl<F: Application> System<F> {
    /// `true` if the last command (+2800) is 3 or 5: the test `((s − 3) & ~2) == 0` of the drag steps.
    #[must_use]
    pub fn is_dragging(&self, p: Id<Partition>) -> bool {
        ((self.partitions[p].last_command - 3) & !2) == 0
    }

    /// `DCM2_g_node::drag_status()` (0x42dda0): the status of the drag data, or 0 with no drag data.
    #[must_use]
    pub fn drag_status(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].drag.map_or(0, |d| d.status)
    }

    /// `DCM2_g_node::set_drag_status(s)` (0x42de60): a node with no drag data does not change.
    pub fn set_drag_status(&mut self, g: Id<GNode>, status: i32) {
        if let Some(d) = &mut self.g_nodes[g].drag {
            d.status = status;
        }
    }

    /// `true` if the drag type `kind` of `g` takes the path of the type 0 in `DCM2_g_node::prepare_drag` (0x432920)
    /// and `apply_drag` (0x433fe0): the type 0, or the type 1 of a geometry with no angular freedom (slot 83,
    /// `angular_freedoms`), for example a point or a circle. O(1).
    ///
    /// The other drag functions have their own tests. `set_drag_transform` (0x430690) and `reset_drag` (0x42ff00)
    /// test `type & ~9`. The jiggle (0x436eb0) tests the type and the rigid freedoms. `unfix_drag_freedom` (0xb41f00)
    /// tests the type and the geometry type.
    #[must_use]
    pub fn general_drag(&self, g: Id<GNode>, kind: i32) -> bool {
        kind == DRAG_GENERAL || (kind == DRAG_TRANSLATION && angular_freedoms(self.geometry(g).kind.0) <= 0)
    }

    /// `DCM2_g_node::init_drag(type)` (0x42ec50): make the drag data if necessary (`DragData::NEW`), and write the
    /// drag type.
    pub fn init_drag(&mut self, g: Id<GNode>, kind: i32) {
        self.g_nodes[g].drag.get_or_insert(DragData::NEW).kind = kind;
    }

    /// `DCM2_g_node::set_fixed_state(state, reason)` (0x5e6110). Slot 93 (`update_unmovable_status`,
    /// `update_unmovable_status_for`) acts only for a set g node and for a member of a set.
    ///
    /// The reasons 0 and 5 call `now_fixed` for the state 0, which changes only the deduce tables (task B.6). The
    /// reasons 2 and 3 set bit 27 of +488 for the state 0 and clear it for the other states. The reasons 1 and 4 write
    /// only the state.
    pub fn set_fixed_state(&mut self, g: Id<GNode>, state: FixedState, reason: u32) {
        self.g_nodes[g].fixed = state;
        self.update_unmovable_status_for(g, state);
        let node = &mut self.g_nodes[g];
        if matches!(reason, 2 | 3) {
            if state == FixedState::FIXED {
                node.flags |= 0x0800_0000;
            } else {
                node.flags &= !0x0800_0000;
            }
        }
    }

    /// `DCM2_idimension_system::prepare_drag(n, nodes, transformations, matrices, values, command, a7, &last)`
    /// (0x436530). The result is `None` after a user abort, else the last status. O(n log n) in the nodes, as
    /// `order_dcm`.
    ///
    /// 1. The byte +2785 = 0 and the last status 0.
    /// 2. A reset partition (`is_reset`: the last command is 0) takes the reset path: `set_executing(command)`,
    ///    `reset(false, false, true, false)`, the apply-transforms state 1 (`mov esi, 1` at 0x4369ca), `order_dcm` if
    ///    option 10160 (`FORDER_DRAG`) is on, `initialise_nodes(false)`, `reset_inversion_caches`, and the abort test
    ///    with `clean_up_abort`.
    /// 3. A partition that is not reset (the drag after a drag with no reset): with `e_status` 1 or 3,
    ///    [`Self::inter_eq_current`], `splines_and_conics_inter_eq_current(false)` (the curve "inter" of each spline),
    ///    and [`Self::update_inversion_inter_caches`], and the last status 1. The `e_status` 3 becomes 1. With
    ///    `e_status` 2 (the drag after an undo): [`Self::toggle_status`], the exchange of the curves "previous" and
    ///    "inter" of each spline and the reload of "previous", and [`Self::undo_inversions_to_previous`],
    ///    then with the last `e_status` (+2792) 3 [`Self::toggle_to_inter_status`] and
    ///    [`Self::undo_inversions_to_inter`], else [`Self::inter_eq_current`] and
    ///    [`Self::update_inversion_inter_caches`]. The last status is 0, and the `e_status` becomes 1.
    /// 4. `set_executing(command)` again, then the drag arrays. For each drag: the node, the type, the identity
    ///    transform, and the value 0. If the node is not fixed by a lock, the transform reads the matrix
    ///    (`set_transform(m, A, E)`), and a radius drag ([`dragging_radius`]) reads the value. A transform that is the
    ///    identity to E and the linear accuracy gives the node the bit 0x100 of +488. With `e_status` 0, `init_drag`
    ///    makes the drag data. The original keeps the arrays if the count of the drags does not change, and writes
    ///    each entry again.
    /// 5. `replace_offsets`.
    ///
    /// # Panics
    ///
    /// For a drag type other than 0, 1, and 2 (the ellipse radius, offset, scale, and position drags, task K.5), and
    /// for the panics of [`Self::set_unmovable`] of a dragged set.
    pub fn prepare_drag(&mut self, p: Id<Partition>, drags: &[Drag], command: i32) -> Option<bool> {
        self.partitions[p].solved_statuses_set = false;
        let mut last = false;
        if self.partitions[p].last_command == 0 {
            self.partitions[p].last_command = command;
            self.reset_with(p, false, false, true, false);
            self.globals.apply_state = ApplyState(1);
            if self.globals.options.flag(ORDER_DRAG) {
                self.order_dcm(p);
            }
            self.initialise_nodes(p, false);
            self.reset_inversion_caches(p);
            if self.user_abort(false) {
                self.clean_up_abort(p);
                return None;
            }
        } else {
            let e_status = self.partitions[p].e_status;
            if e_status == 2 {
                self.toggle_status(p);
                // `splines_and_conics_swap_previous_inter` and `splines_and_conics_previous_eq_current(false, true)`.
                self.drag_splines_after_undo(p);
                self.undo_inversions_to_previous(p);
                if self.partitions[p].last_e_status == 3 {
                    self.toggle_to_inter_status(p);
                    self.undo_inversions_to_inter(p);
                } else {
                    self.inter_eq_current(p);
                    self.update_inversion_inter_caches(p);
                }
                self.partitions[p].e_status = 1;
            } else if e_status == 1 || e_status == 3 {
                self.inter_eq_current(p);
                self.drag_splines_inter_eq_current(p);
                self.update_inversion_inter_caches(p);
                self.partitions[p].e_status = 1;
                last = true;
            }
        }
        self.partitions[p].last_command = command;
        let (angular, epsilon, accuracy) = (
            self.globals.resolutions.angular,
            self.globals.resolutions.relative,
            self.globals.linear_accuracy,
        );
        let n = drags.len();
        let mut arrays = DragArrays {
            nodes: Vec::with_capacity(n),
            types: Vec::with_capacity(n),
            transforms: Vec::with_capacity(n),
            values: Vec::with_capacity(n),
        };
        for drag in drags {
            let g = drag.node;
            let kind = drag.transformation;
            assert!(
                matches!(
                    kind,
                    DRAG_GENERAL | DRAG_TRANSLATION | DRAG_RADIUS | DRAG_OLD_RADIUS | DRAG_OLD_GENERAL
                ),
                "the drag type {kind} in prepare_drag (0x436530) comes with task K.5"
            );
            // A general drag of a set that can move (slot 94, `unmovable(null)`) with one fixed member (`n_fixed`,
            // 0x960770, and `fixed_gn`, 0x960780) becomes a translation drag if the type bit of that member is in
            // 0xF407A, else the type 0.
            let mut kind = kind;
            if kind == DRAG_GENERAL && self.geometry(g).type_bit & SET_TYPE_BITS != 0 && !self.set_unmovable(g) {
                let data = self.app_set_data(g);
                if data.fixed_members == 1 {
                    let member = data.fixed_member.expect("a set with one fixed member keeps it at +576");
                    kind = i32::from(self.geometry(member).type_bit & 0xF_407A != 0);
                }
            }
            let mut t = Transform2d::IDENTITY;
            let mut value = 0.0;
            if !self.fixing_by_lock(g) {
                t.set_transform(Some(&drag.matrix), angular, epsilon, None, None, None);
                if dragging_radius(kind) {
                    value = drag.value;
                }
            }
            if t.am_i_identity(epsilon, accuracy) {
                self.g_nodes[g].flags |= G_DRAG_IDENTITY;
            }
            if self.partitions[p].e_status == 0 {
                // The drag data of a member of a set keeps the type 8 only for a set of the geometry type 7, else it
                // gets the type 0. The drag arrays keep the type 8.
                let data_kind = match self.my_set(g) {
                    Some(set) if kind == DRAG_OLD_RADIUS && self.geometry(set).kind.0 != 7 => DRAG_GENERAL,
                    _ => kind,
                };
                self.init_drag(g, data_kind);
            }
            arrays.nodes.push(g);
            arrays.types.push(kind);
            arrays.transforms.push(t);
            arrays.values.push(value);
        }
        self.partitions[p].drag_arrays = arrays;
        self.replace_offsets(p);
        Some(last)
    }

    /// `DCM2_idimension_system::update_inversion_inter_caches()` (0x63c7e0):
    /// `DCM2_geometry::update_inversion_flag_inter_cache` (0x6636b0) on each geometry of the unknown, the resolved,
    /// and the unresolved list. For a circle (the type bits 0x404), bit 1 of +376 becomes bit 2. O(n).
    pub fn update_inversion_inter_caches(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let geometry = self.geometry_mut(g);
                if geometry.type_bit & CIRCLE_TYPE_BITS != 0 {
                    let flags = geometry.inversion_376;
                    geometry.inversion_376 = if flags & 4 == 0 { flags & !2 } else { flags | 2 };
                }
            }
        }
    }

    /// `DCM2_idimension_system::reset_inversion_caches()` (0x63c7a0): `DCM2_geometry::reset_inversion_flag_cache`
    /// (0x663690) on each geometry of the unknown, the resolved, and the unresolved list. A circle (the type bits
    /// 0x404) loses the bits 0 to 2 of +376. O(n).
    pub fn reset_inversion_caches(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let geometry = self.geometry_mut(g);
                if geometry.type_bit & CIRCLE_TYPE_BITS != 0 {
                    geometry.inversion_376 &= !7;
                }
            }
        }
    }

    /// `DCM2_idimension_system::replace_offsets(n, transformations, null)` (0x435f30). O(n) in the drags.
    ///
    /// The function replaces a dragged offset curve (its node data has the slot `offset_node`) by its base node when
    /// the type is `DCM_DT_OFFSET_DISTANCE` or the base node is free. The flags of the two walks have no effect after
    /// the call. A drag of the slice has no offset curve, thus no node changes.
    ///
    /// # Panics
    ///
    /// For a dragged offset curve (the type bits 0xF0000): `ensure_drag_data` of the base node comes with task K.5.
    pub fn replace_offsets(&self, p: Id<Partition>) {
        for &g in &self.partitions[p].drag_arrays.nodes {
            assert!(
                self.geometry(g).type_bit & OFFSET_TYPE_BITS == 0,
                "the drag of an offset curve in replace_offsets (0x435f30) comes with task K.5"
            );
        }
    }

    /// `DCM2_g_node::prepare_drag(type, status)` (0x432920) on each dragged node: step 2 of `prepare_for_resolve`
    /// (0x64eaf0) with the status `2 − byte +2592`. O(n) in the drags.
    ///
    /// The node gets the drag status. A translation drag (type 1) of a geometry with angular freedoms (slot 83) whose
    /// global fixed state is 2 makes a translation-only line ([`Self::make_trans_only_line`] with `(false, false)`),
    /// if the node has no set or its set is not fixed (+140 of the set is not 0). The other types change nothing
    /// more.
    ///
    /// # Panics
    ///
    /// Where [`Self::make_trans_only_line`] panics.
    pub fn prepare_drag_nodes(&mut self, p: Id<Partition>) {
        let status = 2 - i32::from(self.partitions[p].drag_a8);
        let arrays = &self.partitions[p].drag_arrays;
        let pairs: Vec<(Id<GNode>, i32)> = arrays.nodes.iter().copied().zip(arrays.types.iter().copied()).collect();
        for (g, kind) in pairs {
            self.set_drag_status(g, status);
            let translation = kind == DRAG_TRANSLATION && angular_freedoms(self.geometry(g).kind.0) > 0;
            if translation
                && self.global_fixed_state(g) == 2
                && self
                    .my_set(g)
                    .is_none_or(|set| self.g_nodes[set].fixed != FixedState::FIXED)
            {
                self.make_trans_only_line(g, false, false);
            }
        }
    }

    /// Step 13 of `prepare_for_resolve` (0x64eaf0): for each drag that `DCM2_dragged_geometry_analyser::add`
    /// (0x42a850) accepts, `apply_drag`. O(n) in the drags.
    ///
    /// The analyser accepts each node with no set, and gives a member of a set to the `DCM2_set_freedom_info` of its
    /// set (`set_freedom_info_add`). After `apply_drag`, the node gets the flag of the `DCM2_auto_reset_flag`
    /// of the step: a second drag of the same node then goes past the tests of the unmovable nodes in
    /// [`Self::apply_drag_flagged`].
    ///
    /// Measured with `gdb` in the `wide` model of the seed 2269: the drag of a control point of a spline in the
    /// internal rigid set of the spline goes to `DCM2_set_freedom_info::add` (0x42a6c0) with an empty info, which gives
    /// 1. Then `apply_drag` gives the control point the drag status 4 and does not move it.
    ///
    /// # Panics
    ///
    /// Where [`Self::apply_drag_flagged`] panics.
    pub fn apply_drags(&mut self, p: Id<Partition>) {
        let arrays = &self.partitions[p].drag_arrays;
        let pairs: Vec<(Id<GNode>, i32)> = arrays.nodes.iter().copied().zip(arrays.types.iter().copied()).collect();
        let mut infos: HashMap<Id<GNode>, SetFreedomInfo> = HashMap::new();
        let mut flagged: HashSet<Id<GNode>> = HashSet::new();
        for (g, kind) in pairs {
            let accepted = match self.my_set(g) {
                None => true,
                Some(set) => {
                    let mut info = infos.remove(&set).unwrap_or_default();
                    let accepted = self.set_freedom_info_add(set, &mut info, g, kind);
                    infos.insert(set, info);
                    accepted
                }
            };
            if accepted {
                self.apply_drag_flagged(g, kind, flagged.contains(&g));
                flagged.insert(g);
            }
        }
    }

    /// `DCM2_set_freedom_info::add(g, type)` (0x42a6c0) of the info of the set `set`: `true` if the drag of the member
    /// `g` goes to `apply_drag`. O(1).
    ///
    /// The info keeps the first position drag (+8), the second position drag or the line (+16), and the value drag
    /// (+24) of the set.
    ///
    /// 1. With the two position drags, a set of the geometry type 10 or a value drag gives `false`.
    /// 2. A radius, scale, or offset distance drag (`dragging_radius`, the types 2 thru 4 and 8, the type 6, and the
    ///    type 5) becomes the value drag if there is none (`true`), else `false`.
    /// 3. A drag that is not a position drag (`dragging_position`: the types 0, 1, 8, and 9) gives `true`.
    /// 4. A line: with no second drag, it becomes the second drag (`true`). A line parallel to the second drag
    ///    (`DCM2_g_node::parallel`, the parallel class +148) gives `false`. Else `true`, and it becomes the first drag
    ///    if there is none.
    /// 5. A node with a type bit of 0xA703800 gives `true`. With no first drag, the node becomes the first drag
    ///    (`true`). A node of the identity class (+144, more than 0) of the first drag, or concentric to it (the
    ///    concentric class +152), gives `false`. Else the node becomes the second drag if there is none. The result
    ///    is `true`.
    fn set_freedom_info_add(&self, set: Id<GNode>, info: &mut SetFreedomInfo, g: Id<GNode>, kind: i32) -> bool {
        if info.second.is_some() && info.first.is_some() && (self.geometry(set).kind.0 == 10 || info.value.is_some()) {
            return false;
        }
        if dragging_radius(kind) || kind == 6 || kind == 5 {
            if info.value.is_none() {
                info.value = Some(g);
                return true;
            }
            return false;
        }
        if kind & !9 != 0 {
            return true;
        }
        if self.geometry(g).kind == GeometryKind::LINE {
            let Some(second) = info.second else {
                info.second = Some(g);
                return true;
            };
            if self.same_parallel_class(second, g) {
                return false;
            }
            if info.first.is_none() {
                info.first = Some(g);
            }
            return true;
        }
        if self.geometry(g).is_not_geometry() {
            return true;
        }
        let Some(first) = info.first else {
            info.first = Some(g);
            return true;
        };
        let class = self.g_nodes[first].identity_class;
        if (class > 0 && class == self.g_nodes[g].identity_class) || self.concentric(first, g) {
            return false;
        }
        if info.second.is_none() {
            info.second = Some(g);
        }
        true
    }

    /// `DCM2_g_node::apply_drag(type, flag)` (0x433fe0) with a node that has no flag of the step: refer to
    /// [`Self::apply_drag_flagged`].
    ///
    /// # Panics
    ///
    /// As [`Self::apply_drag_flagged`].
    pub fn apply_drag(&mut self, g: Id<GNode>, kind: i32) {
        self.apply_drag_flagged(g, kind, false);
    }

    /// `DCM2_g_node::apply_drag(type, flag)` (0x433fe0). `flagged` is `true` if the node has the flag of the step.
    ///
    /// A node with a type bit of 0xA703800 does not change. A node with no flag gets the drag status 4 and does not
    /// change if it cannot move (slot 94, `unmovable`), or if the spline count of the global data (+28) is not 0, its
    /// set has fixed members (`n_fixed`, +568), and a member of the set (from the head of the member list) is a fixed
    /// spline (the type 5 with +140 equal to 0). Else the status 3 and the switch on the drag type: for the types 0,
    /// 9, and 1 with no angular freedom (slot 83), [`Self::set_drag_position`]. For the types 0 and 9 with angular
    /// freedoms, [`Self::set_drag_rotate`]. For the type 1 with angular freedoms, [`Self::set_drag_translate`]. For
    /// the types 2 thru 4, [`Self::set_drag_radius`] and the bit 0x800000 of +488. For the type 8,
    /// [`Self::set_drag_position`] and the same bit. The other types do nothing more. The temporary view mode 0 of the
    /// original changes the view only with the manager globals byte +19, which the mode 0 does not set.
    ///
    /// # Panics
    ///
    /// For the drag types 5 (`set_drag_offset_distance`) and 6 (`set_drag_scale`). Also where
    /// [`Self::set_drag_position`], [`Self::set_drag_rotate`], [`Self::set_drag_translate`], and
    /// [`Self::set_drag_radius`] panic.
    pub fn apply_drag_flagged(&mut self, g: Id<GNode>, kind: i32, flagged: bool) {
        if self.geometry(g).is_not_geometry() {
            return;
        }
        if !flagged && (self.unmovable(g) || self.drag_held_by_fixed_spline(g)) {
            self.set_drag_status(g, DRAG_NOT_APPLIED);
            return;
        }
        self.set_drag_status(g, DRAG_APPLIED);
        let angular = angular_freedoms(self.geometry(g).kind.0) > 0;
        match kind {
            DRAG_GENERAL | DRAG_OLD_GENERAL | DRAG_TRANSLATION if !angular => self.set_drag_position(g, kind),
            DRAG_GENERAL | DRAG_OLD_GENERAL => self.set_drag_rotate(g),
            DRAG_TRANSLATION => self.set_drag_translate(g),
            DRAG_RADIUS..=4 => {
                self.set_drag_radius(g, kind);
                self.g_nodes[g].flags |= G_DRAG_VALUE;
            }
            DRAG_OLD_RADIUS => {
                self.set_drag_position(g, kind);
                self.g_nodes[g].flags |= G_DRAG_VALUE;
            }
            5 | 6 => panic!("the drag type {kind} in apply_drag (0x433fe0) comes with task K.5"),
            // The default of the switch.
            _ => {}
        }
    }

    /// The set test of `apply_drag` (0x434070 thru 0x434100): `true` if the spline count of the global data (+28) is
    /// not 0, the node has a set (`my_set`), the set has fixed members (`n_fixed`, +568), and a member of the set
    /// (slot 26, from the head) is a fixed spline (the type 5 with +140 equal to 0). O(m) in the members.
    fn drag_held_by_fixed_spline(&self, g: Id<GNode>) -> bool {
        let p = self.partition_of(g);
        if self.partitions[p].global_data.splines == 0 {
            return false;
        }
        let Some(set) = self.my_set(g) else {
            return false;
        };
        if self.app_set_data(set).fixed_members <= 0 {
            return false;
        }
        self.set_members(set)
            .into_iter()
            .any(|m| self.geometry(m).kind == GeometryKind::SPLINE && self.g_nodes[m].fixed == FixedState::FIXED)
    }

    /// `DCM2_g_node::set_drag_position(type)` (0x433db0) for a point and a circle. O(n + b), as
    /// [`Self::make_drag_partner`].
    ///
    /// - A point with the manager globals byte +245 (`DCM2_set_force_min_dist_drag`) gets
    ///   `add_minimum_constraint(null)` ([`Self::add_minimum_constraint`]), with or without a set.
    /// - A point with no set and the byte +245 clear becomes fixed (`set_fixed_state(0, 1)`).
    /// - A point in a set (`my_set(false)`) with the byte +245 clear, and a circle with a drag type other than 8, get
    ///   a point partner: `make_drag_partner(POINT, true)`. Then `DCM2_depth_root_seed_list::replace(node, partner)`
    ///   (0x35c130) on the seed list +2640 ([`Self::replace_depth_seed`]).
    /// - A circle with the drag type 8 becomes fixed (`set_fixed_state(0, 1)`).
    /// - The other geometry types do not change.
    pub fn set_drag_position(&mut self, g: Id<GNode>, kind: i32) {
        match self.geometry(g).kind.0 {
            0 => {
                if self.globals.backdoor.force_min_dist_drag {
                    self.add_minimum_constraint(g, g);
                } else if self.my_set(g).is_some() {
                    let partner = self.make_drag_partner(g, GeometryKind::POINT, true);
                    self.replace_depth_seed(self.partition_of(g), g, partner);
                } else {
                    self.set_fixed_state(g, FixedState::FIXED, 1);
                }
            }
            2 if kind == DRAG_OLD_RADIUS => self.set_fixed_state(g, FixedState::FIXED, 1),
            2 => {
                let partner = self.make_drag_partner(g, GeometryKind::POINT, true);
                self.replace_depth_seed(self.partition_of(g), g, partner);
            }
            _ => {}
        }
    }

    /// `DCM2_g_node::set_drag_rotate()` (0x433890). O(n + b), as [`Self::make_drag_partner`].
    ///
    /// - A line with no set, and the type 4: the node becomes fixed (`set_fixed_state(0, 1)`).
    /// - An ellipse (the type 3): a point partner (`make_drag_partner(POINT, true)`, refer to `drag_partner`), then
    ///   `make_rotating_line(true, false)` (refer to `drag_ellipse`). The PARALLEL of the rotating line gets the drag
    ///   construction bit. The ellipse stays free.
    /// - The other types (0, 2, and more than 10) do not change.
    ///
    /// # Panics
    ///
    /// For a line in a set (`make_drag_partner(LINE)`, task B.5), for the types 5 and 6 (the point partner of a
    /// parametric curve, task B.3), and for the sets (the types 7 to 10, task B.5).
    pub fn set_drag_rotate(&mut self, g: Id<GNode>) {
        match self.geometry(g).kind.0 {
            1 => {
                assert!(
                    self.my_set(g).is_none(),
                    "set_drag_rotate (0x433890) of a line in a set comes with task B.5"
                );
                self.set_fixed_state(g, FixedState::FIXED, 1);
            }
            3 => {
                self.make_drag_partner(g, GeometryKind::POINT, true);
                let parallel = self.make_rotating_line(g, true, false);
                self.set_drag_construction(parallel);
            }
            4 => self.set_fixed_state(g, FixedState::FIXED, 1),
            kind @ 5..=10 => panic!(
                "set_drag_rotate (0x433890) of the geometry type {kind} comes with task B.3 (the parametric curves) or \
                 task B.5 (the sets)"
            ),
            _ => {}
        }
    }

    /// `DCM2_g_node::unfix_drag_freedom(type, last, unknown_list)` (0xb41f00) for a point (`unfix_point_position`,
    /// 0xb40e30) and a line with the type 0 (`unfix_line_rotate`, 0xb41140, refer to `drag_partner`). The result is 0,
    /// 1, or 2.
    ///
    /// A node with the drag status 4 gives 0. Else the switch on the geometry type: a point gets
    /// `unfix_point_position`. A line with the drag type 1 gets [`Self::unfix_line_translate`], with the drag type 9
    /// [`Self::unfix_line_unspecified`], and with another drag type `unfix_line_rotate`. A circle (the
    /// types 2 and 12) with the drag type 2 gets [`Self::unfix_radius_freedom`], and with a drag type other than 2 and
    /// 8 [`Self::unfix_circle_position`] with `last`. An ellipse (the type 3) with the drag type 1 gets
    /// [`Self::unfix_ellipse_translate`], and with the drag type 0 or 9 [`Self::unfix_ellipse_rotate`]. A set (the
    /// types 7 thru 10) with the drag type 1 gets [`Self::unfix_set_translate`], and a uni- or a bi-scalable set with
    /// another drag type gives 0. Slot 92 (`update_unmovable_status`) at the end changes nothing for a node of a
    /// partition list, and writes +528 of a set (`DCM2_set_g_node::update_unmovable_status`, 0x95e470).
    ///
    /// # Panics
    ///
    /// For the other cases of the switch (task K.5), and where `unfix_point_position`, `unfix_line_rotate`, and the
    /// ellipse functions panic.
    pub fn unfix_drag_freedom(&mut self, g: Id<GNode>, kind: i32, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        if self.drag_status(g) == DRAG_NOT_APPLIED {
            return 0;
        }
        let result = match (self.geometry(g).kind.0, kind) {
            (0, _) => self.unfix_point_position(g, last, unknown),
            (1, DRAG_TRANSLATION) => self.unfix_line_translate(g, unknown),
            (1, DRAG_OLD_GENERAL) => self.unfix_line_unspecified(g, unknown),
            (1, _) => self.unfix_line_rotate(g, unknown),
            (2 | 12, DRAG_RADIUS) => self.unfix_radius_freedom(g, kind, last, unknown),
            (2 | 12, k) if k != 8 => self.unfix_circle_position(g, last, unknown),
            (3, DRAG_TRANSLATION) => self.unfix_ellipse_translate(g, last, unknown),
            (3, DRAG_GENERAL | 9) => self.unfix_ellipse_rotate(g, last, unknown),
            (7..=10, DRAG_TRANSLATION) => self.unfix_set_translate(g, last, unknown),
            // A uni- or a bi-scalable set with another drag type gives 0.
            (8 | 9, _) => 0,
            (geometry_kind, _) => panic!(
                "unfix_drag_freedom (0xb41f00) of the geometry type {geometry_kind} with the drag type {kind} comes \
                 with task K.5"
            ),
        };
        // Slot 92 (`update_unmovable_status`): the function of a set (0x95e470) writes +528.
        if self.is_app_set(g) {
            self.update_set_unmovable_status(g);
        }
        result
    }

    /// `DCM2_g_node::unfix_point_position(last, U)` (0xb40e30). The result is 0, 1, or 2. O(b) in the bonds, plus
    /// [`Self::add_minimum_constraint`].
    ///
    /// Slot 183 (`get_scaling_bonds`, 0x911a40) gives `false` at once, because the counts of the non-rigid sets
    /// (global data +104, +108, and +112) are 0 in the port. Then (measured in `c8_over_defined`):
    ///
    /// - A fixed point (+140 is 0): the point becomes free (`set_fixed_state(2, 0)`). A resolved point gives 0. Else
    ///   the graph node of the point (its set, for a member) goes to the head of `U` (slot 20), and each chain of +248 gets slot 202
    ///   ([`Self::move_to_unknown_list`]). With `last`, [`Self::add_minimum_constraint`] gives the point a point
    ///   partner and a minimum DISTANCE, and the result is 1. Else 2.
    /// - A point that is not fixed: [`Self::unfix_point_partner`].
    ///
    /// # Panics
    ///
    /// Where [`Self::unfix_point_partner`] panics.
    fn unfix_point_position(&mut self, g: Id<GNode>, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        if self.g_nodes[g].fixed != FixedState::FIXED {
            return self.unfix_point_partner(g, last, unknown);
        }
        self.set_fixed_state(g, FixedState::FREE, 0);
        // `DCM2_s_node::resolved` (0x9d6ff0): the status of the state is 6 thru 15.
        if (6..=15).contains(&self.s_status(g)) {
            return 0;
        }
        // Slot 20 of the graph node (`DCM2_g_node::graph_node`): the set of a member goes to `U`.
        let graph = self.graph_node(g);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, graph, Some(unknown), None);
        // Each chain of +248 (a list that ends at a null entry) gets slot 202 (`move_to_unknown_list(U, true)`,
        // 0x2d6930 for a chain g node). The bool argument has no effect.
        let p = self.partition_of(g);
        for c in self.g_nodes[g].chains.clone() {
            self.move_to_unknown_list(p, c, unknown);
        }
        if last {
            self.add_minimum_constraint(g, g);
            return 1;
        }
        2
    }

    /// The path of `unfix_point_position` (0xb40e30) for a point that is not fixed: the release of its drag partner.
    /// The result is 0, 1, or 2. O(b) in the bonds of the partner.
    ///
    /// 1. A COINCIDENT of the partner ([`Self::drag_partner_bond`], the partner of a point in a set from
    ///    `set_drag_position`) that is not resolved goes (slot 21). The graph node G of its first bond
    ///    (`DCM2_h_node::graph_node`: the set of a member) then goes to the head of `U` (slot 20). With `last`,
    ///    [`Self::add_minimum_constraint`] comes before that move, and the result is 1. Else the partner goes to the
    ///    head of `U` after G, gets the identity class (+144) +2508 + 1 of the partition, `set_partner(null)`, and
    ///    the result 2.
    /// 2. Else the DISTANCE of the partner (the minimum d node of [`Self::add_minimum_constraint`]) that is not
    ///    renormalised (slot 82, `false` in the port) and not resolved goes (slot 21). Then slot 177
    ///    ([`Self::move_now_resolvable_to_unknown_list`]) of the graph node of its first bond (the set of a member), slot 20 of the partner (the
    ///    head of `U`), `set_partner(null)`, and the result 2. Measured in `c8_over_defined`: the first bond is on the
    ///    dragged point, and slot 177 moves the point.
    /// 3. Else 0.
    ///
    /// # Panics
    ///
    /// Where [`Self::add_minimum_constraint`] and [`Self::move_now_resolvable_to_unknown_list`] panic.
    pub fn unfix_point_partner(&mut self, g: Id<GNode>, last: bool, unknown: Id<NodeList<GNode>>) -> i32 {
        if let Some(d) = self.drag_partner_bond(g, ConstraintKind::COINCIDENT)
            && !self.d_resolved(d)
        {
            let partner = self
                .drag_partner(g)
                .expect("unfix_point_position (0xb40e30) needs the drag partner of the point");
            let graph = self.graph_node(self.bonds[self.d_nodes[d].bonds[0]].g_node);
            self.erase_between_fixed(d);
            if last {
                self.add_minimum_constraint(g, g);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, graph, Some(unknown), None);
                return 1;
            }
            move_to_list(&mut self.g_nodes, &mut self.g_lists, graph, Some(unknown), None);
            let p = self.partition_of(g);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
            let plan = &mut self.partitions[p].plan;
            plan.identity_count += 1;
            let identity = plan.identity_count;
            self.g_nodes[partner].identity_class = identity;
            self.set_partner(g, None);
            return 2;
        }
        let Some(d) = self.drag_partner_bond(g, ConstraintKind::DISTANCE) else {
            return 0;
        };
        if self.d_resolved(d) {
            return 0;
        }
        // `DCM2_h_node::graph_node` of the first bond: the set of a member (measured with `gdb` in the drag of a
        // member of an over-defined scalable set, the API seed 2509: slot 177 of the set moves nothing).
        let first = self.graph_node(self.bonds[self.d_nodes[d].bonds[0]].g_node);
        self.erase_between_fixed(d);
        let p = self.partition_of(g);
        self.move_now_resolvable_to_unknown_list(p, first, unknown);
        let partner = self
            .drag_partner(g)
            .expect("unfix_point_position (0xb40e30) needs the drag partner of the point");
        move_to_list(&mut self.g_nodes, &mut self.g_lists, partner, Some(unknown), None);
        self.set_partner(g, None);
        2
    }

    /// The drag part of `DCM2_idimension_system::unfix_and_resolve(n, spline_freedoms, false)` (0xb42550) for a mode
    /// that is not 3, with no spline freedom and no object at +3280. The result is `false` if `resolve_more` stops.
    /// O(n) in the drags, plus the resolves.
    ///
    /// The walk goes from the last drag i = n − 1 to the first. Each node with a drag status that is not 4 gets
    /// geometry slot 27 (`reset_transform(false)`). Then `unfix_drag_freedom` with `last` = (i = 0): the result 0 for
    /// the first drag gives `resolve_more(true)` and the end. The result 1 gives `resolve_more(false)` and the same
    /// node again. The result 2 (LABEL_39) gives [`Self::last_unfix_depths`] in the mode 0, then `resolve_more(i ==
    /// 0)`. In the other modes, the depth manager gets `re_initialise` only if the partial resolve is permitted,
    /// which the port does not permit.
    ///
    /// The mode 3 (the decompiled lines after the loop of the other modes) does not read the results of
    /// `unfix_drag_freedom`: each drag, from the last to the first, gets slot 27 if its drag status is not 4, and then
    /// `unfix_drag_freedom` with `last` = (i = 0). Then `resolve_more(true)`, also with no drag.
    pub fn unfix_and_resolve(&mut self, p: Id<Partition>) -> bool {
        let arrays = &self.partitions[p].drag_arrays;
        let pairs: Vec<(Id<GNode>, i32)> = arrays.nodes.iter().copied().zip(arrays.types.iter().copied()).collect();
        let mode = self.partitions[p].mode;
        if mode == 3 {
            for (i, &(g, kind)) in pairs.iter().enumerate().rev() {
                if self.drag_status(g) != DRAG_NOT_APPLIED {
                    self.reset_transform(g, false);
                }
                let _ = self.unfix_drag_freedom(g, kind, i == 0, self.partitions[p].unknown);
            }
            return self.resolve_more(p, true);
        }
        for (i, &(g, kind)) in pairs.iter().enumerate().rev() {
            loop {
                if self.drag_status(g) != DRAG_NOT_APPLIED {
                    self.reset_transform(g, false);
                }
                match self.unfix_drag_freedom(g, kind, i == 0, self.partitions[p].unknown) {
                    1 => {
                        if !self.resolve_more(p, false) {
                            return false;
                        }
                    }
                    2 => {
                        if mode == 0 {
                            let earlier: Vec<Id<GNode>> = pairs[..i].iter().map(|&(x, _)| x).collect();
                            self.last_unfix_depths(p, &earlier);
                        }
                        if !self.resolve_more(p, i == 0) {
                            return false;
                        }
                        break;
                    }
                    _ if i == 0 => return self.resolve_more(p, true),
                    _ => break,
                }
            }
        }
        true
    }

    /// The depths of the mode 0 after the result 2 of `unfix_drag_freedom` (`unfix_and_resolve`, 0xb42550, the
    /// decompiled lines after LABEL_39). O(n) in the unknown list, plus `set_depth` for each node of `earlier`.
    ///
    /// 1. Each node of the unknown list (+56) gets the depth `node_count + 1`.
    /// 2. Each dragged node x before the present drag (`earlier`, from the first drag) gets slot 109
    ///    (`set_depth(1, x, DCM2_rigid_collection(x))`).
    ///
    /// Measured in `c8_circle_tangent_lines`: the concentric point and the partner get the depth 3.
    pub fn last_unfix_depths(&mut self, p: Id<Partition>, earlier: &[Id<GNode>]) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let depth = i32::try_from(nodes.len() + 1).expect("the count of the unknown list is an int");
        for g in nodes {
            self.g_nodes[g].depth = depth;
        }
        for &x in earlier {
            let rc = self.rigid_collection(x);
            self.set_depth(x, 1, Some(x), Some(&rc), 0);
        }
    }

    /// `DCM2_geometry::reset_transform(a1)` (geometry slot 27, 0x5b3300). O(1).
    ///
    /// v is the slot S(state). In the states 4, 5, 8, and 13 (the bit set 0x2130), with the g2 byte +136 clear: with
    /// `a1` or with bit 0 of the geometry byte +372 clear, slot v becomes the inverse of slot 1. Else slot v becomes
    /// the identity, and bit 2 of +376 goes. In each other case, slot v becomes the identity. The identity of the types
    /// 8 and 9 is the directed identity of the scale direction (slot 77 or 78 with (false, true)). The inverse is
    /// `set_inverse(slot 1, E)` ([`Transform2d::set_inverse`]): slot v keeps the kind of its scale object.
    pub fn reset_transform(&mut self, g: Id<GNode>, a1: bool) {
        let state = self.globals.apply_state;
        let epsilon = self.globals.resolutions.relative;
        let undone = self.globals.prepare_undone;
        let geometry = self.geometry_mut(g);
        let v = state.slot();
        let held = geometry.flags_372 & 1 != 0;
        if state.composes_with_slot_1() && !undone && (a1 || !held) {
            let slots = &mut geometry.slots.slots;
            let slot_1 = slots[1];
            slots[v].set_inverse(&slot_1, epsilon);
            return;
        }
        if matches!(geometry.kind.0, 8 | 9) {
            let e = self.aniso_set_direction(g, true);
            self.geometry_mut(g).slots.slots[v].set_directed_identity(e);
        } else {
            geometry.slots.slots[v].set_identity();
        }
        let geometry = self.geometry_mut(g);
        if state.composes_with_slot_1() && !undone {
            geometry.inversion_376 &= !4;
        }
    }

    /// `DCM2_g_node::reset_drag(type)` (0x42ff00) for the drag types 0, 1, and 9: the abort path of `drag` (0x438850).
    /// O(b) in the active bonds of the drag partner and of the translation-only line.
    ///
    /// A node with the status 3 and the fixed state 0 becomes free (`set_fixed_state(2, 0)`). A node with the status 3
    /// that is not fixed: each active bond of the drag partner, then of the translation-only line, then of the
    /// rotating line gets `DCM2_d_node::make_passive` (0x4077b0). A node with the status 3 or 4 then gets the status
    /// 5. `reset_drag_children` acts only on the split children,
    /// which the port does not have.
    ///
    /// # Panics
    ///
    /// For the status 3 with a drag type other than 0, 1, and 9: the radius bonds of the types 2, 3, 4, and 8 come
    /// with task K.5.
    pub fn reset_drag(&mut self, g: Id<GNode>, kind: i32) {
        let status = self.drag_status(g);
        if status == DRAG_APPLIED {
            assert!(
                matches!(kind, 0 | 1 | 9),
                "reset_drag (0x42ff00) of the drag type {kind} comes with task K.5"
            );
            if self.g_nodes[g].fixed == FixedState::FIXED {
                self.set_fixed_state(g, FixedState::FREE, 0);
            } else {
                // The original walks the rotating line two times. The first walk makes its bonds passive, thus the
                // active count of the second walk is 0.
                let helpers = [
                    self.drag_partner(g),
                    self.drag_trans_only_line(g),
                    self.drag_rotating_line(g),
                ];
                for helper in helpers.into_iter().flatten() {
                    for h in self.active_bonds(helper) {
                        self.make_passive(self.bonds[h].d_node);
                    }
                }
            }
        }
        if matches!(self.drag_status(g), DRAG_APPLIED | DRAG_NOT_APPLIED) {
            self.set_drag_status(g, DRAG_RESET);
        }
    }

    /// `DCM2_g_node::reset_drag_status(type)` (0x4314c0). O(n·b) in the nodes of the walk, as [`Self::drag_radius`].
    ///
    /// The node gets the status 5, and each split child (`DCM2_g_node::child(i)`, from the index 0 until the null
    /// child) gets `reset_drag_status(type)`. Then the r node of `drag_radius(drag_radius_type(type))`: with no r node,
    /// or with an r node whose radius bond is on the node itself, the function stops. Else the owner of the radius bond
    /// becomes the node, and the loop starts again.
    pub fn reset_drag_status(&mut self, g: Id<GNode>, kind: i32) {
        let mut this = g;
        loop {
            self.set_drag_status(this, DRAG_RESET);
            let children = self.split_nodes.children.get(&this).cloned().unwrap_or_default();
            for child in children {
                self.reset_drag_status(child, kind);
            }
            let Some(r) = self.drag_radius(this, drag_radius_type(kind)) else {
                return;
            };
            let owner = self.radius_bonds[self.r_nodes[r].bond].g_node;
            if owner == this {
                return;
            }
            this = owner;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    fn system() -> (System<TestApp>, [Id<GNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        (s, [g1, g2])
    }

    fn drag(node: Id<GNode>, tx: f64) -> Drag {
        Drag {
            node,
            matrix: [[1.0, 0.0, tx], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            value: 0.0,
            transformation: 0,
        }
    }

    #[test]
    fn prepare_drag_makes_the_arrays_and_the_drag_data() {
        let (mut s, [g1, g2]) = system();
        let p = s.partition_of(g1);
        let last = s.prepare_drag(p, &[drag(g1, 1.0), drag(g2, 0.0)], 5);
        assert_eq!(last, Some(false));
        let q = &s.partitions[p];
        assert_eq!(q.last_command, 5);
        assert_eq!(q.drag_arrays.nodes, vec![g1, g2]);
        assert_eq!(q.drag_arrays.transforms[0].tx, 1.0);
        assert_eq!(s.globals.apply_state, ApplyState(1));
        // Only the identity transform gives the bit 0x100.
        assert_eq!(s.g_nodes[g1].flags & G_DRAG_IDENTITY, 0);
        assert_ne!(s.g_nodes[g2].flags & G_DRAG_IDENTITY, 0);
        assert_eq!(s.g_nodes[g1].drag.map(|d| (d.kind, d.status)), Some((0, 0)));
    }

    #[test]
    fn the_translation_of_a_point_takes_the_path_of_the_type_0() {
        let (mut s, [g1, g2]) = system();
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let line = s.add_g(AppPtr::from_addr(3)).expect("a line");
        assert!(s.general_drag(g1, DRAG_GENERAL) && s.general_drag(g1, DRAG_TRANSLATION));
        assert!(s.general_drag(line, DRAG_GENERAL) && !s.general_drag(line, DRAG_TRANSLATION));
        assert!(!s.general_drag(g1, 2));
        let p = s.partition_of(g1);
        let mut translation = drag(g1, 1.0);
        translation.transformation = DRAG_TRANSLATION;
        assert_eq!(s.prepare_drag(p, &[translation, drag(g2, 0.0)], 5), Some(false));
        assert_eq!(s.partitions[p].drag_arrays.types, vec![DRAG_TRANSLATION, DRAG_GENERAL]);
        s.apply_drag(g1, DRAG_TRANSLATION);
        assert_eq!(
            (s.g_nodes[g1].fixed, s.drag_status(g1)),
            (FixedState::FIXED, DRAG_APPLIED)
        );
    }

    #[test]
    fn prepare_drag_with_no_drag_makes_empty_arrays() {
        let (mut s, [g1, _]) = system();
        let p = s.partition_of(g1);
        assert_eq!(s.prepare_drag(p, &[], 5), Some(false));
        assert!(s.partitions[p].drag_arrays.nodes.is_empty());
        assert!(s.unfix_and_resolve(p));
    }

    #[test]
    fn unfix_and_resolve_in_the_mode_3_releases_each_drag_and_resolves_once() {
        let (mut s, [g1, g2]) = system();
        let p = s.partition_of(g1);
        assert_eq!(s.prepare_drag(p, &[drag(g1, 1.0), drag(g2, 0.0)], 5), Some(false));
        for g in [g1, g2] {
            s.apply_drag(g, DRAG_GENERAL);
            assert_eq!(s.g_nodes[g].fixed, FixedState::FIXED);
        }
        s.partitions[p].mode = 3;
        assert!(s.unfix_and_resolve(p));
        for g in [g1, g2] {
            assert_ne!(s.g_nodes[g].fixed, FixedState::FIXED);
        }
    }

    #[test]
    fn prepare_drag_of_an_undone_partition_toggles_the_statuses() {
        let (mut s, [g1, _]) = system();
        let p = s.partition_of(g1);
        s.partitions[p].last_command = 5;
        s.partitions[p].e_status = 2;
        s.g_nodes[g1].status = 7;
        assert_eq!(s.prepare_drag(p, &[drag(g1, 1.0)], 5), Some(false));
        assert_eq!(s.partitions[p].e_status, 1);
        // `toggle_status` gives the stored status, then `inter_eq_current` copies the status into the inter status.
        assert_eq!(s.g_nodes[g1].previous_status[0], s.g_nodes[g1].status);
    }

    #[test]
    fn prepare_drag_after_a_drag_keeps_the_plan_and_gives_the_last_status() {
        let (mut s, [g1, _]) = system();
        let p = s.partition_of(g1);
        s.partitions[p].last_command = 5;
        s.partitions[p].e_status = 3;
        s.globals.apply_state = ApplyState(4);
        s.g_nodes[g1].status = 7;
        assert_eq!(s.prepare_drag(p, &[drag(g1, 1.0)], 5), Some(true));
        // No reset: the state stays, and the inter status gets the current status. The e_status 3 becomes 1.
        assert_eq!(s.globals.apply_state, ApplyState(4));
        assert_eq!(s.g_nodes[g1].previous_status[0], 7);
        assert_eq!((s.partitions[p].e_status, s.partitions[p].last_command), (1, 5));
        assert_eq!(s.partitions[p].drag_arrays.nodes, vec![g1]);
    }

    #[test]
    fn the_inversion_inter_cache_of_a_circle_gets_the_inversion_bit() {
        let (mut s, [g1, _]) = system();
        s.app.shapes.insert(3, Shape::Circle([0.0, 0.0], 1.0));
        let circle = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        let p = s.partition_of(circle);
        s.geometry_mut(circle).inversion_376 = 4;
        s.geometry_mut(g1).inversion_376 = 4;
        s.update_inversion_inter_caches(p);
        assert_eq!(s.geometry(circle).inversion_376, 6);
        assert_eq!(s.geometry(g1).inversion_376, 4);
        s.geometry_mut(circle).inversion_376 = 3;
        s.update_inversion_inter_caches(p);
        assert_eq!(s.geometry(circle).inversion_376, 1);
    }

    #[test]
    fn apply_drag_fixes_a_free_point_and_skips_a_fixed_point() {
        let (mut s, [g1, g2]) = system();
        s.init_drag(g1, 0);
        s.init_drag(g2, 0);
        s.g_nodes[g2].fixed = FixedState::FIXED;
        s.apply_drag(g1, 0);
        s.apply_drag(g2, 0);
        assert_eq!(s.g_nodes[g1].fixed, FixedState::FIXED);
        assert_eq!((s.drag_status(g1), s.drag_status(g2)), (DRAG_APPLIED, DRAG_NOT_APPLIED));
        // The abort path releases the node and writes the status 5.
        s.reset_drag(g1, 0);
        assert_eq!((s.g_nodes[g1].fixed, s.drag_status(g1)), (FixedState::FREE, DRAG_RESET));
    }

    #[test]
    fn apply_drag_gives_a_circle_a_point_partner_and_keeps_the_circle_free() {
        let (mut s, [g1, _]) = system();
        s.app.shapes.insert(3, Shape::Circle([2.0, 0.9], 0.8));
        let circle = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        s.init_drag(circle, DRAG_TRANSLATION);
        s.init_drag(g1, DRAG_TRANSLATION);
        assert!(s.general_drag(circle, DRAG_TRANSLATION));
        s.apply_drag(circle, DRAG_TRANSLATION);
        assert_eq!(
            (s.g_nodes[circle].fixed, s.drag_status(circle)),
            (FixedState::FREE, DRAG_APPLIED)
        );
        let partner = s.drag_partner(circle).expect("a point partner");
        assert_eq!(s.g_nodes[partner].fixed, FixedState::FIXED);
        // A point has no partner: `set_drag_position` fixes it.
        s.apply_drag(g1, DRAG_TRANSLATION);
        assert_eq!((s.g_nodes[g1].fixed, s.drag_partner(g1)), (FixedState::FIXED, None));
    }

    #[test]
    fn the_translation_of_a_line_gets_a_partner_and_keeps_the_line_free() {
        let (mut s, _) = system();
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let line = s.add_g(AppPtr::from_addr(3)).expect("a line");
        let p = s.partition_of(line);
        let drag = Drag {
            transformation: DRAG_TRANSLATION,
            ..drag(line, 1.0)
        };
        s.prepare_drag(p, &[drag], 5);
        s.prepare_drag_nodes(p);
        assert!(s.drag_trans_only_line(line).is_some());
        s.apply_drag(line, DRAG_TRANSLATION);
        assert_eq!(s.g_nodes[line].fixed, FixedState::FREE);
        assert!(s.drag_partner(line).is_some());
    }

    #[test]
    fn the_last_unfix_of_an_unresolved_point_adds_a_partner_and_a_minimum_distance() {
        let (mut s, [g1, _]) = system();
        let p = s.partition_of(g1);
        let unknown = s.partitions[p].unknown;
        s.init_drag(g1, DRAG_TRANSLATION);
        s.apply_drag(g1, DRAG_TRANSLATION);
        assert_eq!(s.g_nodes[g1].fixed, FixedState::FIXED);
        assert_eq!(s.unfix_drag_freedom(g1, DRAG_TRANSLATION, true, unknown), 1);
        assert_eq!(s.g_nodes[g1].fixed, FixedState::FREE);
        let partner = s.drag_partner(g1).expect("a point partner");
        assert_eq!(s.g_nodes[partner].fixed, FixedState::FIXED);
        assert_eq!(s.geometry(partner).kind, GeometryKind::POINT);
        let view = s.bond_globals().view;
        assert_eq!(s.bond_geometry(partner).value(&view), Vec2::new(0.0, 0.0));
        let d = s
            .drag_partner_bond(g1, ConstraintKind::DISTANCE)
            .expect("the minimum DISTANCE");
        assert!(s.is_a_minimum(d));
        assert_eq!(s.bonds[s.d_nodes[d].bonds[0]].g_node, g1);
        // The second unfix: the point is free, and the DISTANCE is not resolved. A resolved point stays.
        s.set_g_status(g1, 11);
        assert_eq!(s.unfix_drag_freedom(g1, DRAG_TRANSLATION, true, unknown), 2);
        assert_eq!(s.drag_partner(g1), None);
        assert!(!s.d_nodes.contains(d));
        assert_eq!(s.g_lists[unknown].head(), Some(partner));
        // With no partner bond, the result is 0.
        assert_eq!(s.unfix_point_partner(g1, false, unknown), 0);
    }

    #[test]
    fn the_unfix_of_a_resolved_point_gives_0_and_releases_it() {
        let (mut s, [g1, _]) = system();
        let unknown = s.partitions[s.partition_of(g1)].unknown;
        s.init_drag(g1, DRAG_GENERAL);
        s.apply_drag(g1, DRAG_GENERAL);
        s.set_g_status(g1, 11);
        assert_eq!(s.unfix_drag_freedom(g1, DRAG_GENERAL, false, unknown), 0);
        assert_eq!((s.g_nodes[g1].fixed, s.drag_partner(g1)), (FixedState::FREE, None));
    }

    #[test]
    fn set_fixed_state_writes_bit_27_only_for_the_reasons_2_and_3() {
        let (mut s, [g1, _]) = system();
        s.set_fixed_state(g1, FixedState::FIXED, 1);
        assert_eq!(s.g_nodes[g1].flags & 0x0800_0000, 0);
        s.set_fixed_state(g1, FixedState::FIXED, 2);
        assert_ne!(s.g_nodes[g1].flags & 0x0800_0000, 0);
        s.set_fixed_state(g1, FixedState::FREE, 3);
        assert_eq!(
            (s.g_nodes[g1].fixed, s.g_nodes[g1].flags & 0x0800_0000),
            (FixedState::FREE, 0)
        );
    }

    #[test]
    fn reset_transform_writes_the_identity_or_the_inverse_of_slot_1() {
        let (mut s, [g1, _]) = system();
        let mut t = Transform2d::IDENTITY;
        t.tx = 2.0;
        s.geometry_mut(g1).slots.slots[0] = t;
        s.geometry_mut(g1).slots.slots[1] = t;
        s.globals.apply_state = ApplyState(1);
        s.reset_transform(g1, false);
        assert_eq!(s.geometry(g1).slots.slots[0], Transform2d::IDENTITY);
        // The state 4 with bit 0 of +372 clear: the inverse of slot 1. With the bit set and a1 false: the identity.
        s.globals.apply_state = ApplyState(4);
        s.geometry_mut(g1).flags_372 = 0;
        s.reset_transform(g1, false);
        assert_eq!(s.geometry(g1).slots.slots[0].tx, -2.0);
        s.geometry_mut(g1).flags_372 = 1;
        s.reset_transform(g1, false);
        assert_eq!(s.geometry(g1).slots.slots[0], Transform2d::IDENTITY);
        s.reset_transform(g1, true);
        assert_eq!(s.geometry(g1).slots.slots[0].tx, -2.0);
    }
}
