//! The compute of a drag (task K.5, second part): the jiggle of the dragged geometries (0x436eb0), the target
//! transform of a dragged node (`set_drag_transform`, 0x430690), the full compute and the incremental compute of
//! `drag` (0x438850), and the dragging result (0x438550) (notes section 72).
//!
//! The full compute runs in the apply-transforms state 2 (slot 2). The dragged nodes there have a jiggled transform,
//! and each node that the compute moves gets the incremental bit (bit 0 of +488). The incremental compute runs in the
//! state 4 (slot 0 ∘ slot 1) when an undo of the previous state is possible, else in the state 1 (slot 0). The
//! dragged nodes there have the target transform, and only the nodes with the incremental bit are computed again.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::enums::DraggingResult;
use dcm_types::ffi;

use super::drag_plan::{DRAG_RESET, DRAG_TRANSFORMED};
use super::drag_radius::{DRAG_RADIUS, drag_radius_type};
use super::jiggle::PerturbationGenerator;
use super::nodes::{Bond, DNode, FixedState, GNode};
use super::rigid_freedoms::{RigidFreedoms, rigid_type};
use super::type_classes::{FcState, GComp, TypeClass};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;

/// The internal status `RESOLVED` (11).
const RESOLVED: i32 = 11;

/// The type bits of the sets (`DCM2_set_g_node`).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The bit of the g node flag word +488 that `mark_incremental` (0x5f3fa0) sets.
pub const G_INCREMENTAL: u32 = 0x1;

/// The bit of the g node flag word +488 that makes `compute_incremental_core` compute a node that has no incremental
/// bit.
const G_COMPUTE_AGAIN: u32 = 0x40;

/// The factor of offset 1 in `make_transform2` (the double at 0xb9f268).
const OFFSET_1: f64 = 1.928_374_65;

/// The kinds of the first end that `DCM2_d_node::splitting_equivalence` (0x406060) refuses (the bit set 0xFBFEFF8).
const SPLIT_REFUSED_FIRST: u64 = 0x0FBF_EFF8;

/// The kinds of the second end that `DCM2_d_node::splitting_equivalence` refuses (the bit set 0x7BFEFF8).
const SPLIT_REFUSED_SECOND: u64 = 0x07BF_EFF8;

/// `D3U_vec2::normalise()` (0xb5f710) in place: `v / |v|` (`divpd`) with the scaled length ([`Vec2::length`]), or
/// (1, 0) for a length that is not more than 1e-20 (the decompiler prints this double as 9.999999999999999e-21). A NaN
/// length gives the division. O(1).
pub(super) fn normalise_in_place(v: Vec2) -> Vec2 {
    let len = v.length();
    if len <= 1.0e-20 {
        Vec2::new(1.0, 0.0)
    } else {
        Vec2::new(v.x / len, v.y / len)
    }
}

/// The incremental compute statuses of +2816 (`DCM2_incremental_compute_status`) that `drag` writes.
pub mod incremental {
    /// 0: no incremental compute
    pub const NONE: i32 = 0;
    /// 1: the full compute is complete
    pub const COMPLETE: i32 = 1;
    /// 3: the full compute is not complete
    pub const NOT_COMPLETE: i32 = 3;
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::set_incremental_status(s)` (0x659c60): the dword +2816.
    pub fn set_incremental_status(&mut self, p: Id<Partition>, status: i32) {
        self.partitions[p].incremental_status = status;
    }

    /// `DCM2_g_node::mark_incremental()` (0x5f3fa0): bit 0 of +488. O(n) in the resolved list for a parametric curve
    /// or a set, else O(1).
    ///
    /// A parametric curve (the types 4 to 6), and a set (a type bit of 0x4000380) that is not the type 10, then walk
    /// the resolved list (+72) of the partition of the node (slot 28, `idim_sys`) from the head: each node with no bit
    /// 0 gets this function. Thus each node of the resolved list gets the bit.
    ///
    /// `gdb` measured `b3_comsol_spline` (the step 30) and the CAD model of the seed 100: the mark of the spline marks
    /// the points of the resolved list that do not have the bit, in the sequence of the list. A scalable set walks
    /// the same list: the set g node is in the lists of its partition.
    pub fn mark_incremental(&mut self, g: Id<GNode>) {
        self.g_nodes[g].flags |= G_INCREMENTAL;
        let geometry = self.geometry(g);
        let kind = geometry.kind.0;
        let set = geometry.type_bit & SET_TYPE_BITS != 0 && kind != 10;
        if !(4..=6).contains(&kind) && !set {
            return;
        }
        let p = self.partition_of(g);
        for node in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
            if self.g_nodes[node].flags & G_INCREMENTAL == 0 {
                self.mark_incremental(node);
            }
        }
    }

    /// `DCM2_idimension_system::set_incrementals(on)` (0x65a410): with `on`, [`Self::mark_incremental`] on each node
    /// of the resolved list. Else each node loses bit 0 of +488. O(n).
    pub fn set_incrementals(&mut self, p: Id<Partition>, on: bool) {
        let resolved = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            if on {
                self.mark_incremental(g);
            } else {
                self.g_nodes[g].flags &= !G_INCREMENTAL;
            }
        }
    }

    /// `DCM2_idimension_system::jiggle_dragged_geometries(a1, a2, null, null, 0)` (0x436eb0). The result is `false`
    /// with no drag. O(n) in the drags.
    ///
    /// The jiggle number v starts at 1 (4 with `a2`). For each drag, `transform_for_jiggled_drag` gives the jiggled
    /// transform T of the number v and the rigid freedoms F of a set (one flag set for all the drags). The kind of F
    /// selects the path of the types 0, 1, and 9 (decompiled lines 78 thru 160):
    ///
    /// - The types 0 and 9: with the kind 0, T. With the kind 2 (a fixed position c), T then the translation
    ///   c − T(c), thus c does not move. With the kinds 1, 3, and 4, the node gets T only with `a1`.
    /// - The type 1: with the kinds 0 and 1, T. With the kind 3 (a fixed line with the direction d), the translation
    ///   of T becomes |t|·d. With the kinds 2 and 4, the node gets T only with `a1`.
    ///
    /// Then with `a1`, [`Self::set_drag_transform`] gives T to the node. Without `a1`, slot 236
    /// (`transform_geometry(T, false)`) applies T to the set of the node (`my_set`), else to the node. Then the
    /// translation-only line (drag data +24) and the rotating line (+40) get T in the same way, and the drag partner
    /// gets the transform of `transform_for_jiggled_drag` with no change of the kind (decompiled lines 111 thru 125).
    /// If the byte +2592 is clear, v becomes v + 1, and 1 after 10. At the end, the manager globals byte +27 becomes
    /// 1. The port has no reader of that byte.
    ///
    /// The radius drag (type 2, measured in `c8_radius_drag`): the value is `r + o`, with r the radius in the present
    /// view (geometry slot 54, `radius(true)`) and o the offset of `transform_for_jiggled_drag`. With `a1`,
    /// [`Self::set_drag_transform`] gets T and that value. Without `a1`, the geometry gets `then_offset_1(value − r)`,
    /// with r read again, and T has no effect.
    ///
    /// # Panics
    ///
    /// For a drag type other than 0, 1, 2, and 9 (the ellipse radius, offset, and scale drags, task K.5).
    pub fn jiggle_dragged_geometries(&mut self, p: Id<Partition>, a1: bool, a2: bool) -> bool {
        let arrays = &self.partitions[p].drag_arrays;
        if arrays.nodes.is_empty() {
            return false;
        }
        let pairs: Vec<(Id<GNode>, i32)> = arrays.nodes.iter().copied().zip(arrays.types.iter().copied()).collect();
        let mut v = if a2 { 4 } else { 1 };
        let mut flagged = HashSet::new();
        for (g, kind) in pairs {
            let Some((jiggled, offset, freedoms)) = self.transform_for_jiggled_drag(p, g, kind, v, Some(&mut flagged))
            else {
                continue;
            };
            assert!(
                matches!(kind, 0 | 1 | 2 | 9),
                "jiggle_dragged_geometries (0x436eb0) of the drag type {kind} comes with task K.5"
            );
            let mut t = jiggled;
            // `None`: the path LABEL_53, which gives T only with `a1`.
            let full = match (kind, freedoms.kind) {
                (DRAG_RADIUS, _) => None,
                (0 | 9, rigid_type::NONE) | (1, rigid_type::NONE | rigid_type::DIRECTION) => Some(()),
                (0 | 9, rigid_type::POSITION) => {
                    let c = freedoms.position;
                    t.then_translate(c - t.apply(c));
                    Some(())
                }
                (1, rigid_type::LINE) => {
                    let length = Vec2::new(t.tx, t.ty).length();
                    t.set_translation(freedoms.direction * length);
                    Some(())
                }
                _ => None,
            };
            if kind == DRAG_RADIUS {
                self.jiggle_radius(g, kind, &t, offset, a1);
            } else if a1 {
                self.set_drag_transform(g, kind, &t, None, true);
            } else if full.is_some() {
                if let Some(set) = self.my_set(g) {
                    self.transform_geometry(set, &t);
                } else {
                    let geometry_kind = self.geometry(g).kind.0;
                    assert!(
                        !(4..=6).contains(&geometry_kind),
                        "a_regenerated_parametric (0x7953c0) in jiggle_dragged_geometries comes with task B.3"
                    );
                    self.transform_geometry(g, &t);
                }
                let lines = [self.drag_trans_only_line(g), self.drag_rotating_line(g)];
                for line in lines.into_iter().flatten() {
                    self.transform_geometry(line, &t);
                }
                if let Some(partner) = self.drag_partner(g) {
                    self.transform_geometry(partner, &jiggled);
                }
            }
            if !self.partitions[p].drag_a8 {
                v += 1;
                if v >= 11 {
                    v = 1;
                }
            }
        }
        true
    }

    /// The case 2 of `jiggle_dragged_geometries` (0x436eb0, the decompiled cases 2 and LABEL_46): the jiggle of a
    /// radius drag with the offset o. O(b), as [`Self::set_drag_transform`].
    ///
    /// The value is `r + o` (`addsd` of the offset to the radius r of geometry slot 54, `radius(true)`). With `a1`,
    /// [`Self::set_drag_transform`] gets T, the value, and `a4` = `true`. Else geometry slot 54 is read again as r2,
    /// and the slot of the state gets `then_offset_1(value − r2)` (`DCM2_geometry::then_offset_1`, 0x5bad50). The
    /// port then changes the jiggle number as for the other types. With one drag, `c8_radius_drag` cannot show the
    /// jiggle number after the `break` of the decompiled case 2 (not read in the disassembly).
    pub fn jiggle_radius(&mut self, g: Id<GNode>, kind: i32, t: &Transform2d, offset: f64, a1: bool) {
        let view = self.bond_globals().view;
        let value = self.bond_geometry(g).radius(&view) + offset;
        if a1 {
            self.set_drag_transform(g, kind, t, Some(value), true);
        } else {
            let radius = self.bond_geometry(g).radius(&view);
            self.then_offset_1(g, value - radius);
        }
    }

    /// `DCM2_idimension_system::transform_for_jiggled_drag(node, type, v, &freedoms, &T, &offset, flagged, 0)`
    /// (0x436b60). The result is the jiggled transform, its offset, and the rigid freedoms of a set, or `None`.
    /// `flagged` is the `DCM2_flagged_g_nodes` of the caller. O(b) in the bonds of the node, plus O(m) in the members
    /// of a set.
    ///
    /// 1. A member of a set whose slot 95 ([`Self::unmovable_without_dragged`]) gives `true` gives `None`.
    /// 2. The rigid freedoms F: a set reads its own slot 90 ([`Self::fixed_rigid_freedoms`] with `true`), and a member
    ///    reads slot 90 of its set. With `flagged`, only the first push of the node reads them. A node with no set,
    ///    and a node that is in `flagged` already, have no freedoms.
    /// 3. The generator (0xb2a090) does not scale. With the kind 2 of F (a fixed position), it rotates only. With the
    ///    kind 3 (a fixed line), it translates only. Else it translates, and it rotates for the drag types 0 and 9.
    ///    Its size (+32) is 1.0.
    /// 4. `set_scale_and_make_transform` (0x602580) with the factor `v·0.1`: the centre of `gnode_find_centre`
    ///    (0x601a00) is the fixed position of a set (slot 90 of the set with `false` gives the kind 2), if the set
    ///    has a fixed member (slot 87, the count +568). Else the centre is (0, 0).
    ///    - `make_transform2` (0xb2a610): the offset `((md·s)·size)·1.92837465` with s = factor + 1, and the
    ///      transform of `make_transform1`.
    ///    - [`Self::set_scale_if_trf_too_big`]: if it gives a new size, `make_transform2` runs again with that size.
    ///    - [`Self::adjust_translation_direction`] acts only on a point with a COINCIDENT bond to a parametric
    ///      curve of the application at a discontinuity, and on the point members of a rigid set (the type 10).
    ///
    /// A direction class (`DCM2_g_node::direction_class`, 0xb37320) with the fixed state 3 (`fc_state`, 0xb327a0)
    /// stops the rotation. Measured with `gdb` in the CAD model of the seed 8839 (a line parallel to a line with a
    /// LOCK_DIRECTION): the first call has no class and rotates, and the next calls have a class with the state 3.
    ///
    /// # Panics
    ///
    /// For the scale drag (type 6), for a direction class in types tables that the make did not complete, and for the
    /// panics of [`Self::adjust_translation_direction`].
    pub(crate) fn transform_for_jiggled_drag(
        &self,
        p: Id<Partition>,
        g: Id<GNode>,
        kind: i32,
        v: i32,
        flagged: Option<&mut HashSet<Id<GNode>>>,
    ) -> Option<(Transform2d, f64, RigidFreedoms)> {
        let _ = p;
        let set = self.my_set(g);
        if set.is_some_and(|s| self.unmovable_without_dragged(s)) {
            return None;
        }
        assert!(
            kind != 6,
            "the scale drag in transform_for_jiggled_drag (0x436b60) comes with task K.5"
        );
        let geometry = self.geometry(g);
        // The node whose slot 90 gives the freedoms: the set itself, or the set of a member.
        let owner = if geometry.type_bit & SET_TYPE_BITS != 0 {
            Some(g)
        } else {
            set
        };
        let first = match flagged {
            Some(flagged) => owner.is_some() && flagged.insert(g),
            None => owner.is_some(),
        };
        let freedoms = match owner {
            Some(o) if first => self.fixed_rigid_freedoms(o, true),
            _ => RigidFreedoms::new(),
        };
        // A direction class with the fixed state (3) stops the rotation (decompiled lines 54 to 62).
        let fixed_direction = self
            .jiggle_direction_class(g)
            .is_some_and(|c| self.type_classes.class_unchecked(c).state == FcState::Fixed);
        let rotate = (kind == 9 || kind == 0) && !fixed_direction;
        let (translate, rotate) = match freedoms.kind {
            rigid_type::POSITION => (false, rotate),
            rigid_type::LINE => (true, false),
            _ => (true, rotate),
        };
        let mut generator = PerturbationGenerator::new(&self.globals, 1.0, rotate);
        generator.translate = translate;
        let centre = self.gnode_find_centre(g);
        let factor = f64::from(v) * 0.1;
        let make_transform2 = |generator: &PerturbationGenerator| {
            let s = factor + 1.0;
            let offset = ((generator.minimum_distance() * s) * generator.size) * OFFSET_1;
            (generator.make_transform1(centre, factor), offset)
        };
        let (mut t, mut offset) = make_transform2(&generator);
        if let Some(size) = self.set_scale_if_trf_too_big(&generator, g, &t) {
            generator.size = size;
            (t, offset) = make_transform2(&generator);
        }
        self.adjust_translation_direction(g, &mut t);
        Some((t, offset, freedoms))
    }

    /// `DCM2_gnode_perturbation_generator::adjust_translation_direction(g, T)` (0x602280). O(b) in the bonds of `g`,
    /// or of the members of a rigid set, plus the discontinuities of their curves.
    ///
    /// 1. A point (the type 0): each active bond (the count +16 of the list +168) of the split original of `g` (slot
    ///    66, `split_original`) goes to [`Self::coi_to_discontinuity`]. A second bond that gives `true` ends the
    ///    function with no change.
    /// 2. A rigid set (the type 10): each point member of the member list (slot 26), from the head, does the same with
    ///    its split original. A member with two such bonds gives no bond. A second member with one such bond ends the
    ///    function with no change.
    /// 3. With one bond, u = `D3U_vec2::normalise` of the translation of T and the vector v of the last call of
    ///    `coi_to_discontinuity` (each call that finds the discontinuity writes v, also when it then gives `false`): if
    ///    −L (manager globals +88) > u % v, the translation of T becomes its negative (`set_translation`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::coi_to_discontinuity`].
    fn adjust_translation_direction(&self, g: Id<GNode>, t: &mut Transform2d) {
        let mut v = Vec2::ZERO;
        let mut chosen = None;
        match self.geometry(g).kind.0 {
            0 => {
                for h in self.active_bonds(self.split_original(g)) {
                    if self.coi_to_discontinuity(h, &mut v) {
                        if chosen.is_some() {
                            return;
                        }
                        chosen = Some(h);
                    }
                }
            }
            10 => {
                for m in self.set_members(g) {
                    if self.geometry(m).kind.0 != 0 {
                        continue;
                    }
                    let mut found = None;
                    let mut twice = false;
                    for h in self.active_bonds(self.split_original(m)) {
                        if self.coi_to_discontinuity(h, &mut v) {
                            if found.is_some() {
                                twice = true;
                                break;
                            }
                            found = Some(h);
                        }
                    }
                    if twice {
                        continue;
                    }
                    if let Some(h) = found {
                        if chosen.is_some() {
                            return;
                        }
                        chosen = Some(h);
                    }
                }
            }
            _ => return,
        }
        if chosen.is_none() {
            return;
        }
        let translation = t.translation();
        let u = normalise_in_place(translation);
        if -self.globals.resolutions.linear > u.dot(v) {
            t.set_translation(Vec2::new(-translation.x, -translation.y));
        }
    }

    /// `DCM2_g_node_util::coi_to_discontinuity(h, &v)` (0x60abf0): `true` if the d node of the bond `h` is a
    /// COINCIDENT (+236 is 6) whose other end is a parametric curve of the application (the type 4) at a
    /// discontinuity. O(n) in the discontinuities of the curve, with the callbacks of their curve data.
    ///
    /// 1. t is the help parameter of the d node on the curve (slot 197, [`Self::enquire_help_parameter`]).
    /// 2. For each discontinuity i from 1 thru `parametric_n_discons` (slot 73): slot 74 (`parametric_discon_data`,
    ///    0x7723c0) gives the parameter, the point, and the first derivative of the lower side, with the transform.
    ///    If t and the parameter are equal (slot 85, [`Self::parameter_values_equal`]), slot 74 gives the point and
    ///    the first derivative D of the upper side. Then v = normalise(D upper) − normalise(D lower). If L (manager
    ///    globals +88) > |v|, the result is `false`. Else v becomes `D3U_vec2::normalise(v)` and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of the help parameter, of the discontinuity map, and of `parameter_values_equal`.
    fn coi_to_discontinuity(&self, h: Id<Bond>, v: &mut Vec2) -> bool {
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
            return false;
        }
        let curve = self.partner(h);
        if self.geometry(curve).kind.0 != 4 {
            return false;
        }
        let t = self.enquire_help_parameter(d, curve);
        let n = self.parametric_curve(curve).n_discons();
        for i in 1..=n {
            let lower = ffi::DCM_discontinuity_side::DCM_DS_LOWER;
            let parameter = self.parametric_curve(curve).discontinuities.parameter(i, false);
            let [_, lower_first] = self.transformed_discon_data(curve, i, lower);
            if !self.parameter_values_equal(curve, t, parameter) {
                continue;
            }
            let upper = ffi::DCM_discontinuity_side::DCM_DS_UPPER;
            let [_, upper_first] = self.transformed_discon_data(curve, i, upper);
            *v = normalise_in_place(upper_first) - normalise_in_place(lower_first);
            if self.globals.resolutions.linear > v.length() {
                return false;
            }
            *v = normalise_in_place(*v);
            return true;
        }
        false
    }

    /// The point and the first derivative of the side `side` of the discontinuity `index` of the curve of `g`: slot 74
    /// (`DCM2_parametric::parametric_discon_data`, 0x7723c0) with `transformed`. In an apply state that is not 0, a
    /// transform T of the geometry that is not the identity (to E and Lg) moves the point (`apply` with E), and the
    /// derivative gets only the rotation of T: (y·s + x·c, y·c + x·(−s)). O(1), and one callback at most.
    fn transformed_discon_data(&self, g: Id<GNode>, index: usize, side: ffi::DCM_discontinuity_side) -> [Vec2; 2] {
        let [point, first, _] = self.discontinuity_curve_data(g, index, side, [true, true, false]);
        let mut point = point.unwrap_or(Vec2::ZERO);
        let mut first = first.unwrap_or(Vec2::ZERO);
        let globals = self.bond_globals();
        let view = globals.view;
        if view.state.0 != 0 {
            let tr = self.bond_geometry(g).transform(&view);
            if !tr.am_i_identity(view.epsilon, globals.accuracy) {
                point = tr.apply_with_tolerance(point, view.epsilon);
                first = Vec2::new(
                    (first.y * tr.s) + (first.x * tr.c),
                    (first.y * tr.c) + (first.x * -tr.s),
                );
            }
        }
        [point, first]
    }

    /// `DCM2_gnode_perturbation_generator::gnode_find_centre(g)` (0x601a00): (0, 0), or for a set g node (slot 228,
    /// `set_gnode`, gives the node only for a set) with a fixed member (slot 87, `contains_fixed`) whose slot 90
    /// ([`Self::fixed_rigid_freedoms`] with `false`) gives the kind 2, the fixed position. O(m) in the members.
    fn gnode_find_centre(&self, g: Id<GNode>) -> Vec2 {
        if !self.is_app_set(g) || self.app_set_data(g).fixed_members <= 0 {
            return Vec2::ZERO;
        }
        let freedoms = self.fixed_rigid_freedoms(g, false);
        if freedoms.kind == rigid_type::POSITION {
            freedoms.position
        } else {
            Vec2::ZERO
        }
    }

    /// `DCM2_g_node::direction_class()` (0xb37320) for `transform_for_jiggled_drag` (0x436b60). O(1).
    ///
    /// # Panics
    ///
    /// If the make of the types tables of the partition of `g` stopped at a case that the port does not have.
    fn jiggle_direction_class(&self, g: Id<GNode>) -> Option<Id<TypeClass>> {
        let p = self.partition_of(g);
        let tt = self.active_tt(p);
        let unported = self
            .type_classes
            .tables
            .get(&(p, tt))
            .and_then(|t| t.unported.as_deref());
        if let Some(reason) = unported {
            panic!(
                "transform_for_jiggled_drag (0x436b60): DCM2_g_node::direction_class (0xb37320) reads the type \
                 classes, but the make of the classes stopped at {reason}"
            );
        }
        self.type_classes.type_class_unchecked(g, GComp::DIRECTION, tt)
    }

    /// `DCM2_gnode_perturbation_generator::set_scale_if_trf_too_big(g, T)` (0x601ac0). The result is the new size of
    /// the generator (+32), or `None`. O(b) in the COINCIDENT bonds of the point and of its circles.
    ///
    /// Only a point (the type 0) can get a new size. With p the position of the point (slot 50, `point_value(true)`)
    /// and m = |T(p) − p|: `comisd L, m` with `jbe` (L is the linear resolution, manager globals +88) continues, else
    /// the result is `None`. The best value b starts at m. For each active COINCIDENT of the point
    /// (`store_all_active(6)`, in the push order) to a circle (the types 2 and 12) with the radius r (slot 54):
    ///
    /// 1. If b > 0.1·r: b becomes 0.1·r unless L ≥ 0.1·r (`cmpnltsd` and `blendvpd`, thus a NaN keeps b).
    /// 2. For each active COINCIDENT of the circle to a point q whose identity class (+144) is 0 or less or is not the
    ///    class of the dragged point: with h = 0.5·|p − q|, if b > h, b becomes h unless L ≥ h.
    ///
    /// If 0.99·m > b, the result is b / m.
    #[must_use]
    pub fn set_scale_if_trf_too_big(
        &self,
        generator: &PerturbationGenerator,
        g: Id<GNode>,
        t: &Transform2d,
    ) -> Option<f64> {
        if self.geometry(g).kind.0 != 0 {
            return None;
        }
        let view = self.bond_globals().view;
        let p = self.bond_geometry(g).value(&view);
        let m = (t.apply(p) - p).length();
        let linear = generator.linear;
        if !jbe(linear, m) {
            return None;
        }
        // `comisd b, c` with `ja`, then `cmpnltsd L, c` and `blendvpd`: c only if L < c (ordered).
        let lower = |best: f64, c: f64| if best > c && linear < c { c } else { best };
        let class = self.g_nodes[g].identity_class;
        let mut best = m;
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
        for h in bonds {
            let circle = self.partner(h);
            if !matches!(self.geometry(circle).kind.0, 2 | 12) {
                continue;
            }
            let r = self.bond_geometry(circle).radius(&view);
            best = lower(best, 0.1 * r);
            let mut points = Vec::new();
            self.store_active_bonds_of_kind(circle, ConstraintKind::COINCIDENT, None, &mut points);
            for k in points {
                let q = self.partner(k);
                let other = self.g_nodes[q].identity_class;
                if self.geometry(q).kind.0 != 0 || (other > 0 && other == class) {
                    continue;
                }
                let position = self.bond_geometry(q).value(&view);
                best = lower(best, 0.5 * (p - position).length());
            }
        }
        (0.99 * m > best).then(|| best / m)
    }

    /// `DCM2_g_node::set_drag_transform(type, T, value, a4)` (slot 108, 0x430690) for a node with no set and the types
    /// 0, 1, 8, and 9 (`type & ~9` is 0). O(n) in the nodes that `collect_splitting_equivalent` gives.
    ///
    /// 1. A node with a parent (slot 48, [`Self::split_parent`]) and the status 1 does not change. A node with a lock
    ///    that fixes it does not change.
    /// 2. `collect_splitting_equivalent(flag, 0, stack)` puts the node and its splitting equivalents on a stack. Each
    ///    node from the top of the stack: an unmovable node with the drag status 5, or a movable node with the status
    ///    11, no set, and `a4` or a root number that is not −1, gets [`Self::set_forward_transform`] and
    ///    [`Self::mark_incremental`].
    /// 3. `drag_transform_tail`: the drag status 6, slot 108 of each split child, the concentric step of the
    ///    pattern nodes, and the position of a point.
    ///
    /// A node with a drag partner (decompiled lines 274 thru 306) does not do the step 2. The slot of the state is
    /// saved (`dcm_transform_from_start`, 0x5b4cd0), and T goes into it (`set_transform_for_drag`). If
    /// [`Self::set_drag_partner_transform`] gives `true`, the saved slot goes back (`dcm_set_transform_for_drag`,
    /// 0x5b5fc0), and the node becomes incremental. Then the step 3 (LABEL_11).
    ///
    /// A set g node has its own slot 108: refer to `set_set_drag_transform` in the module `set_drag`.
    ///
    /// A node with no partner and a translation-only line (refer to `drag_trans_only`) or a rotating line (refer to
    /// `drag_ellipse`) also does not do the step 2: T goes into the slot of the state, the node becomes incremental,
    /// and [`Self::set_drag_partner_transform`] turns the lines onto the node. Then the step 3.
    ///
    /// The types 2 thru 4 (`type & ~9` is not 0, LABEL_88) do not read T: with a value,
    /// [`Self::set_drag_radius_value`]. Then the drag status 6 and slot 108 of each split child. The concentric step
    /// does not run (`type & ~9` is not 0), and the position step has no effect on a node that is not a point.
    ///
    /// # Panics
    ///
    /// For the offset, scale, and other drag types, a set, and a point with a radius drag (task K.5). Also where
    /// [`Self::set_drag_radius_value`] panics.
    pub fn set_drag_transform(&mut self, g: Id<GNode>, kind: i32, t: &Transform2d, value: Option<f64>, a4: bool) {
        if self.is_app_set(g) {
            self.set_set_drag_transform(g, kind, t, value);
            return;
        }
        if self.split_parent(g).is_some() && self.s_status(g) == 1 {
            return;
        }
        if self.fixing_by_lock(g) {
            return;
        }
        if kind & !9 != 0 && matches!(kind, 2..=4) {
            if let Some(v) = value {
                self.set_drag_radius_value(g, kind, v);
            }
            self.set_drag_status(g, DRAG_TRANSFORMED);
            self.drag_split_children(g, kind, t, value);
            assert!(
                self.geometry(g).kind.0 != 0,
                "the position of a point with a radius drag in set_drag_transform (0x430690) comes with task K.5"
            );
            return;
        }
        assert!(
            kind & !9 == 0 && self.geometry(g).type_bit & SET_TYPE_BITS == 0,
            "set_drag_transform (0x430690) of the drag type {kind} or of a set comes with task K.5"
        );
        if self.my_set(g).is_some() {
            self.set_member_drag_transform(g, kind, t, a4);
            self.drag_transform_tail(g, kind, t, value);
            return;
        }
        if self.drag_partner(g).is_some() {
            let k = self.globals.apply_state.slot();
            let saved = self.geometry(g).slots.slots[k];
            self.geometry_mut(g).slots.slots[k] = *t;
            if self.set_drag_partner_transform(g, kind) {
                self.geometry_mut(g).slots.slots[k] = saved;
                self.mark_incremental(g);
            }
            self.drag_transform_tail(g, kind, t, value);
            return;
        }
        if self.drag_trans_only_line(g).is_some() || self.drag_rotating_line(g).is_some() {
            let k = self.globals.apply_state.slot();
            self.geometry_mut(g).slots.slots[k] = *t;
            self.mark_incremental(g);
            self.set_drag_partner_transform(g, kind);
            self.drag_transform_tail(g, kind, t, value);
            return;
        }
        for x in self.collect_splitting_equivalent(g) {
            let moves = if self.unmovable(x) {
                self.drag_status(x) == DRAG_RESET
            } else {
                self.s_status(x) == RESOLVED && self.my_set(x).is_none() && (a4 || self.g_nodes[x].root_number != -1)
            };
            if moves {
                self.set_forward_transform(x, t);
                self.mark_incremental(x);
            }
        }
        self.drag_transform_tail(g, kind, t, value);
    }

    /// The part of [`Self::set_drag_transform`] (0x430690, decompiled lines 410 thru 452) for a node `g` with a set
    /// (`my_set(false)`) and the drag types 0, 1, 8, and 9. The node itself gets no transform. O(1).
    ///
    /// 1. A node with a drag partner gives T to the geometry of the partner, and nothing more: if slot 58 of the
    ///    partner (`computing_object_type`) is not 1 or 2, `DCM2_geometry::set_transform_for_drag(T, last command !=
    ///    3)` (0x5b66c0). With the manager globals byte +33 clear, that function writes T into the slot of the state,
    ///    as [`Self::set_forward_transform`] does.
    /// 2. Without `a4`, nothing more.
    /// 3. A node with a translation-only line or a rotating line gives T to the geometry of the line, and becomes
    ///    incremental.
    /// 4. Else, if the set has the geometry type 10 (`my_set(true)`), is not fixed (+140 is not 0), and has no fixed
    ///    member (slot 87, `contains_fixed`: `n_fixed` +568 is more than 0), slot 108 of the set
    ///    (`DCM2_set_g_node::set_drag_transform(kind, T, null, true)`, 0x9641b0, [`Self::set_set_drag_transform`])
    ///    moves the set.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 2269: the dragged control point of a spline in the internal
    /// rigid set of the spline gets no transform.
    ///
    /// # Panics
    ///
    /// For step 3 (task K.5), and where [`Self::set_set_drag_transform`] panics.
    fn set_member_drag_transform(&mut self, g: Id<GNode>, kind: i32, t: &Transform2d, a4: bool) {
        if let Some(partner) = self.drag_partner(g) {
            self.set_forward_transform(partner, t);
            return;
        }
        if !a4 {
            return;
        }
        assert!(
            self.drag_trans_only_line(g).is_none() && self.drag_rotating_line(g).is_none(),
            "the drag line of a member of a set in set_drag_transform (0x430690) comes with task K.5"
        );
        let Some(set) = self.my_set(g) else {
            return;
        };
        let moves = self.geometry(set).kind.0 == 10
            && self.g_nodes[set].fixed != FixedState::FIXED
            && self.app_set_data(set).fixed_members <= 0;
        if moves {
            self.set_set_drag_transform(set, kind, t, None);
        }
    }

    /// Slot 108 of each split child of `g` (`DCM2_g_node::child(i)`, 0x9b2eb0, from the index 0 until the null
    /// child), with the same type, transform, and value, and `a4` false (`LABEL_13` of 0x430690). O(c) in the
    /// children, plus their calls.
    fn drag_split_children(&mut self, g: Id<GNode>, kind: i32, t: &Transform2d, value: Option<f64>) {
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for child in children {
            self.set_drag_transform(child, kind, t, value, false);
        }
    }

    /// The step 3 of [`Self::set_drag_transform`] for the drag types 0, 1, 8, and 9 (`LABEL_13` thru the end of
    /// 0x430690): the drag status 6, slot 108 of each split child ([`Self::drag_split_children`]), the concentric
    /// step ([`Self::drag_concentric_patterns`]), and the position of a point (geometry slot 169) in the drag data
    /// (+56). The node has no set (the step of the geometry types 5 and 6 with a set). O(b) in the bonds of `g`.
    fn drag_transform_tail(&mut self, g: Id<GNode>, kind: i32, t: &Transform2d, value: Option<f64>) {
        self.set_drag_status(g, DRAG_TRANSFORMED);
        self.drag_split_children(g, kind, t, value);
        self.drag_concentric_patterns(g, t);
        if self.geometry(g).kind.0 == 0 {
            let position = self.bond_geometry(g).value(&self.bond_globals().view);
            if let Some(d) = &mut self.g_nodes[g].drag {
                d.position = position;
            }
        }
    }

    /// `DCM2_g_node::set_forward_transform(T)` (0x430630): if slot 58 (`computing_object_type`, 0x5e5380) is not 1
    /// or 2, the slot of the present state becomes T (`DCM2_geometry::set_transform_for_drag`, 0x5b66c0, with the
    /// manager globals byte +33 clear). O(1).
    ///
    /// `computing_object_type` is 0 for a plain node (no computing object at +304), else slot 58 of the computing
    /// object (`lc_computing_object_type`). The classes of the port give 3 thru 7 and 10, thus the slot of each node
    /// changes. `sub eax, 1` and `cmp eax, 1` with `jbe` (0x430644) give an unsigned test. `gdb` measured the
    /// CAD models of the seeds 6338, 3612, and 3100: a point that a ladder resolved set computes gives the type 7, and
    /// the write (0x43064c) occurs. The classes with the types 1 and 2 are not made in the port.
    pub fn set_forward_transform(&mut self, x: Id<GNode>, t: &Transform2d) {
        let kind = self.lc_computing_object_type(x);
        // The unsigned test of `kind - 1 <= 1` gives the types 1 and 2.
        if matches!(kind, 1 | 2) {
            return;
        }
        let k = self.globals.apply_state.slot();
        self.geometry_mut(x).slots.slots[k] = *t;
    }

    /// The concentric step of `set_drag_transform` (0x430690, decompiled lines 556 thru 592) for the drag types 0, 1,
    /// 8, and 9 (`type & ~9` is 0). O(b) in the bonds of `g`.
    ///
    /// If `g` is a concentric geometry (`a_concentric_geometry`, 0x5913b0: the types 0, 2, 3, 12, and 17) and the
    /// PATTERNED count of the global data (+80) is more than 0, each active bond of `g` (the first n of the list +168,
    /// with n the active count +16, [`Self::active_bonds`]) with a CONCENTRIC d node (the type 2) to a pattern node
    /// (the types 16 and 17) with the drag status 0 gives the pattern node [`Self::set_forward_transform`] and
    /// `mark_incremental`. The CONCENTRIC is the internal constraint of a circular pattern node and its reference.
    fn drag_concentric_patterns(&mut self, g: Id<GNode>, t: &Transform2d) {
        let kind = self.geometry(g).kind.0;
        let concentric = u32::try_from(kind).is_ok_and(|k| k <= 17 && (0x2100D >> k) & 1 != 0);
        if !concentric || self.partitions[self.partition_of(g)].global_data.patterned <= 0 {
            return;
        }
        for h in self.active_bonds(g) {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::CONCENTRIC {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
            let other = self.bonds[pair].g_node;
            let pattern = matches!(self.geometry(other).kind.0, 16 | 17);
            if pattern && self.drag_status(other) == 0 {
                self.set_forward_transform(other, t);
                self.mark_incremental(other);
            }
        }
    }

    /// `DCM2_g_node::collect_splitting_equivalent(flag, 0, stack)` (0x9b2800): the node and, through each bond that
    /// is not passive at the two ends, each node of a splitting equivalence. The result is the stack from the top.
    /// O(n + b) in the nodes and the bonds of the walk.
    ///
    /// The test of the sequence (+320) is −1 or not less than 0, thus it is always true.
    #[must_use]
    pub fn collect_splitting_equivalent(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        self.collect_splitting_equivalent_into(g, &mut stack);
        stack.reverse();
        stack
    }

    /// The recursion of [`Self::collect_splitting_equivalent`]: the push order. The flag of the original is the test
    /// `stack.contains`. O(n) for each node.
    fn collect_splitting_equivalent_into(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        if stack.contains(&g) {
            return;
        }
        stack.push(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let bond = &self.bonds[h];
            let Some(pair) = bond.pair else { continue };
            if bond.passive && self.bonds[pair].passive {
                continue;
            }
            if self.splitting_equivalence(bond.d_node) {
                self.collect_splitting_equivalent_into(self.bonds[pair].g_node, stack);
            }
        }
    }

    /// `DCM2_d_node::splitting_equivalence()` (0x406060): `false` if the type of the first end is in the bit set
    /// 0xFBFEFF8 or the type of the second end is in 0x7BFEFF8. Else `true` for bit 0 of +296 or the d node type 2.
    /// The ends are the graph nodes of the two bonds (`DCM2_h_node::graph_node`, 0x61db60): the set of a set member,
    /// whose type 10 is in the two bit sets.
    #[must_use]
    pub fn splitting_equivalence(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let [b1, b2] = node.bonds;
        let refused = |kind: i32, mask: u64| u32::try_from(kind).is_ok_and(|k| k <= 27 && (mask >> k) & 1 != 0);
        let end = |h: Id<Bond>| self.graph_node(self.bonds[h].g_node);
        if refused(self.geometry(end(b1)).kind.0, SPLIT_REFUSED_FIRST)
            || refused(self.geometry(end(b2)).kind.0, SPLIT_REFUSED_SECOND)
        {
            return false;
        }
        node.flags & 1 != 0 || node.kind.0 == 2
    }

    /// `DCM2_idimension_system::reset_for_compute_for_drag(a1)` (0x4379d0). The result is `false` after an abort or
    /// a failure of `process_chirality_changes`. O(n).
    ///
    /// 1. `reset_status` on the resolved list: each node and each member of a set gets the status 11. Then
    ///    `update_rigid_splines_and_conics`
    ///    (0x636150, refer to `system::spline_reset`).
    /// 2. `reset_geometry_for_compute` and `reset_positioned` on the resolved and the unresolved list.
    /// 3. `re_initialise(b)` on the resolved, the unresolved, and the unknown list, and on the member list of each set
    ///    after the set, with b = `e_status` ≠ 0, the last
    ///    command 1, 5, or 6, and `geometries_in_synch` (0x63be10: the apply-transforms state 4, 5, 8, or 13). The
    ///    flag b acts only on the object at g node +336 and in slot 44 of the node data of a conic (0x5e5700,
    ///    0x5dff60). Slot 44 of a spline (0x999690) does not read b: it writes `rsi` at 0x9996b3 before a read. With b
    ///    false, each object +336 gets its update ([`Self::update_geometry_object`]) in the present state. With b
    ///    true, the update occurs in the state 0, and only if no node is incremental (`any_incremental`, 0x659c50,
    ///    +2816). Measured with `gdb` in the wide model of the seed 18001: the lines of a directed distance get two
    ///    updates in each drag, and no update in the later calls of the same drag. The port does not read b in slot
    ///    44 of a conic.
    /// 4. `DCM2_d_node_list::reset_for_compute(a1)` on the dimension list and the system dimension list: slot 189 of
    ///    each d node, that is the help points (`reset_dimension_help_points`) or the slot of EQUAL_DISTANCE, and the
    ///    reset of the d status (refer to [`Self::reset_d_status`]). Then `DCM2_r_node_list::reset_status` on the radius list
    ///    (+160) and the system radius list (+152) ([`Self::reset_r_statuses`]), and `DCM2_e_node_list::reset_status`
    ///    on the e node list (+184) and the system e node list (+200, which the port does not have).
    /// 5. `reset_drag_status` on each drag, then the abort test.
    /// 6. `process_unresolved` (0x634840): slot 203 of each node of the unresolved list writes its status again with no
    ///    change, but an angular child has its own slot 203 ([`Self::process_unresolved_angular_children`]), which
    ///    reads the directions of its parent (measured with `gdb` in the drags of the CAD model of the seed 14483: a
    ///    part child calls `DCM_line_direction` from `DCM2_angular_g_node::process_unresolved`, 0x35ce40). Then
    ///    [`Self::process_chirality_changes`], `passify_transient_bonds` on the
    ///    resolved list ([`Self::passify_transient_bonds_of_list`]), `reset_all_splines_and_conics` (0x636100,
    ///    measured in the drags of the CAD model of the seed 6281 in the states 2 and 4), and the snap position
    ///    (manager globals byte +28, 0). The passify makes the supports of a resolved set passive again after the
    ///    `restore_graph` of the last compute (measured with `gdb` in `cad_11622_30`: the support count of a point of
    ///    the set stays 1 between the full compute and the incremental compute of a drag).
    /// 7. [`Self::reset_inversions_to_inter`], then [`Self::dynamic_root_update_lists`].
    pub fn reset_for_compute_for_drag(&mut self, p: Id<Partition>, a1: bool) -> bool {
        let q = &self.partitions[p];
        let (resolved, unresolved, unknown) = (q.resolved, q.unresolved, q.unknown);
        // `DCM2_g_node_list::reset_status` (0x72a3c0) also walks the member list of a set: slot 96 of a set
        // (`set_member_statuses(11)`, 0x95c830) gives its members the status 11 (measured with `gdb` in the drags of
        // the generated wide model of seed 15376).
        for g in self.g_list_tree(resolved) {
            self.set_g_status(g, RESOLVED);
        }
        self.update_rigid_splines_and_conics(p);
        // The two list walks (`DCM2_g_node_list::reset_geometry_for_compute`, 0x728670, and `reset_positioned`,
        // 0x727e10) also walk the member list of a set, after the set (slot 26 of each node gives the list), as in
        // `reset_for_compute`. Measured with `gdb` in the wide model 8557: each drag resets the members of a scalable
        // set, and a split child in the set gets slot 1 = inverse(slot 0) in the state 4.
        for list in [resolved, unresolved] {
            for g in self.g_list_tree(list) {
                self.reset_geometry_for_compute(g);
                self.reset_positioned(g);
            }
        }
        let q = &self.partitions[p];
        let state = self.globals.apply_state;
        let b = matches!(q.last_command, 1 | 5 | 6) && matches!(state.0, 4 | 5 | 8 | 13) && q.e_status != 0;
        let update = !b || q.incremental_status == 0;
        // `DCM2_g_node_list::re_initialise` (0x726190) also walks the member list of a set (slot 26), after the set.
        // Measured with `gdb` in the drags of the wide model of the seed 11970: the second drag gives the locked
        // spline, a member of its internal rigid set, the public status 0 there, thus the output sends its new status.
        for list in [resolved, unresolved, unknown] {
            for g in self.g_list_tree(list) {
                if update {
                    // `re_initialise(true)` gives the update in the state 0 (a `DCM2_apply_transforms` scope).
                    if b {
                        self.globals.apply_state = crate::model::view::ApplyState(0);
                    }
                    self.update_geometry_object(g);
                    self.globals.apply_state = state;
                }
                self.re_initialise(g);
            }
        }
        let q = &self.partitions[p];
        for list in [q.dimensions, q.system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                if self.d_nodes[d].kind.0 == 13 {
                    self.equal_distance_reset_for_compute(d);
                } else if self.is_normal_d(d) {
                    // Slot 189 of a NORMAL (0x7422a0) calls the base function first.
                    self.reset_dimension_help_points(p, d, a1);
                    self.normal_reset_for_compute(d);
                } else if self.d_is_directed(d) {
                    // Slot 189 of a directed d node (0x3feaa0) calls the base function first, then tests its p
                    // nodes.
                    self.reset_dimension_help_points(p, d, a1);
                    self.check_directed_reset_for_compute(d);
                } else {
                    self.stop_at_override(d, 189);
                    self.reset_dimension_help_points(p, d, a1);
                }
                self.reset_d_status(d);
            }
        }
        self.reset_r_statuses(p);
        // `DCM2_e_node_list::reset_status` (0x72f330) on the e node list (+184) and the system e node list (+200),
        // which the port does not have.
        self.reset_e_statuses(p);
        let arrays = &self.partitions[p].drag_arrays;
        let pairs: Vec<(Id<GNode>, i32)> = arrays.nodes.iter().copied().zip(arrays.types.iter().copied()).collect();
        for (g, kind) in pairs {
            self.reset_drag_status(g, kind);
        }
        if self.user_abort(false) {
            return false;
        }
        self.process_unresolved_angular_children(unresolved);
        if !self.process_chirality_changes(p) {
            return false;
        }
        self.passify_transient_bonds_of_list(resolved);
        self.reset_all_splines_and_conics(p);
        self.reset_inversions_to_inter(p);
        self.dynamic_root_update_lists(p);
        true
    }

    /// `DCM2_idimension_system::reset_inversions_to_inter()` (0x63c8a0): `DCM2_geometry::reset_inversion_flag_to_inter`
    /// (0x6637c0) on each geometry of the unknown, the resolved, and the unresolved list. For a circle (the type bits
    /// 0x404), bit 2 of +376 becomes bit 1. O(n).
    pub fn reset_inversions_to_inter(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                let geometry = self.geometry_mut(g);
                if geometry.type_bit & 0x404 != 0 {
                    let flags = geometry.inversion_376;
                    geometry.inversion_376 = if flags & 2 == 0 { flags & !4 } else { flags | 4 };
                }
            }
        }
    }

    /// `DCM2_idimension_system::prepare_dragged_geometries_for_compute()` (0x435c80). O(n²) in the drags.
    ///
    /// `regenerate_if_parametric` on each drag from the last acts only on the parametric curves. Then from the last
    /// drag to the first: a node with the status 11 or a node that cannot move gets [`Self::set_drag_transform`] with
    /// its target transform, its value, and `a4` = `true`. If that node then has the drag status 6, each earlier entry
    /// of the same node gives it the status 5 again. The test does not run for the first drag. The transient bonds
    /// of the resolved list are active during the call: `activate_transient_bonds` comes first, and each of the three
    /// exits calls `passify_transient_bonds` ([`Self::activate_transient_bonds_of_list`] and
    /// [`Self::passify_transient_bonds_of_list`]).
    ///
    /// # Panics
    ///
    /// For a parametric curve (task B.3).
    pub fn prepare_dragged_geometries_for_compute(&mut self, p: Id<Partition>) {
        let resolved = self.partitions[p].resolved;
        self.activate_transient_bonds_of_list(resolved);
        let arrays = self.partitions[p].drag_arrays.clone();
        for &g in arrays.nodes.iter().rev() {
            let kind = self.geometry(g).kind.0;
            assert!(
                !(4..=6).contains(&kind),
                "regenerate_if_parametric (0x7966c0) comes with task B.3"
            );
        }
        for i in (0..arrays.nodes.len()).rev() {
            let g = arrays.nodes[i];
            if self.s_status(g) != RESOLVED && !self.unmovable(g) {
                continue;
            }
            self.set_drag_transform(g, arrays.types[i], &arrays.transforms[i], Some(arrays.values[i]), true);
            if i == 0 {
                break;
            }
            if self.drag_status(g) == DRAG_TRANSFORMED {
                for j in (0..i).rev() {
                    if arrays.nodes[j] == g {
                        self.set_drag_status(g, DRAG_RESET);
                    }
                }
            }
        }
        self.passify_transient_bonds_of_list(resolved);
    }

    /// `DCM2_idimension_system::compute_incremental_core()` (0x65a900). The result is `false` after an abort. O(n) in
    /// the nodes, plus the compute.
    ///
    /// An empty resolved list gives `true`. Else the byte +2813 becomes 1, and the walk goes from the head of the
    /// resolved list. A node with no incremental bit and no bit 6 of +488 gets slot 78
    /// ([`Self::non_incremental_compute`]) and slot 186 ([`Self::restore_graph`]). Else the abort test, then
    /// `compute_node(node, true, false, false)`. A failure writes +2813 = 0. A success and a node with no incremental
    /// bit get the flag of the computed nodes (+3112, [`super::Partition::computed`]). At the end: the byte +2721 = 1,
    /// `store_conic_and_spline_positions` (no conic or spline), `DCM2_dynamic_root_update` on each d node of the
    /// dimension list (+104), the system dimension list (+144), and the auto-dimension list (+2912), and the abort test
    /// (not after an abort). Measured with `gdb` in the API models 3, 4, 7, 10, and 11 (sessions with autodimension or
    /// autoconstrain calls and drags, 60 calls of this function): the auto-dimension list is empty at each call.
    pub fn compute_incremental_core(&mut self, p: Id<Partition>) -> bool {
        let resolved = self.partitions[p].resolved;
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, resolved);
        if nodes.is_empty() {
            return true;
        }
        self.partitions[p].computed = Some(std::collections::BTreeSet::new());
        self.partitions[p].compute_complete = true;
        let mut aborted = false;
        for g in nodes {
            if self.g_nodes[g].flags & (G_INCREMENTAL | G_COMPUTE_AGAIN) == 0 {
                self.non_incremental_compute(g);
                self.restore_graph(g);
                self.mark_computed(p, g, true);
                continue;
            }
            if self.user_abort(false) {
                aborted = true;
                break;
            }
            if self.compute_node(p, g, true, false, false) {
                self.mark_computed(p, g, true);
            } else {
                self.partitions[p].compute_complete = false;
            }
        }
        self.partitions[p].computed = None;
        self.partitions[p].walked = true;
        let q = &self.partitions[p];
        for list in [q.dimensions, q.system_dimensions, q.auto_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.d_dynamic_root_update(d);
            }
        }
        !aborted && !self.user_abort(false)
    }

    /// `DCM2_idimension_system::compute_incrementally()` (0x65ab30). The result is `false` after a failure, which
    /// calls [`Self::clean_up_abort`]. O(n), plus the compute.
    ///
    /// After [`Self::compute_incremental_core`], `failing_non_incremental_constraints` tests the constraints of the
    /// nodes that the walk did not compute. With a failure, each resolved node gets the status 11,
    /// `passify_transient_bonds` walks the resolved list, each resolved node gets the incremental bit, and the core
    /// runs again.
    pub fn compute_incrementally(&mut self, p: Id<Partition>) -> bool {
        if self.compute_incremental_core(p) {
            if !self.failing_non_incremental_constraints(p) {
                return true;
            }
            let resolved = self.partitions[p].resolved;
            for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                self.set_g_status(g, RESOLVED);
            }
            self.passify_transient_bonds_of_list(resolved);
            for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                self.mark_incremental(g);
            }
            if self.compute_incremental_core(p) {
                return true;
            }
        }
        self.clean_up_abort(p);
        false
    }

    /// `DCM2_idimension_system::failing_non_incremental_constraints()` (0x437cc0): with the incremental status 1,
    /// [`Self::failing_constraints`] on the resolved list. Else `false`. O(n + b).
    #[must_use]
    pub fn failing_non_incremental_constraints(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].incremental_status != incremental::COMPLETE {
            return false;
        }
        self.failing_constraints(self.partitions[p].resolved)
    }

    /// `failing_constraints(list)` (0x4359f0): `true` if a constraint of a node of `list` (from the head) is not
    /// satisfied. A node whose graph node (`DCM2_g_node::graph_node`, 0x5e52e0: [`Self::my_set`], else the node) has
    /// the incremental bit (bit 0 of +488) is not asked. Each other node asks, in this sequence:
    ///
    /// 1. Slot 107 (`satisfied(1, 1, 0)`) of the d node of each active bond ([`Self::failing_bond_constraints`]).
    /// 2. With slot 120 (`a_resolved_set`), the d node of each support ([`Self::failing_support_constraints`]).
    /// 3. With slot 55 (`system(false)`) false, slot 309 (`variable_g`) and `cf_of_variable_v` (0xb7c300): the v node
    ///    of the cf node of a variable ([`Self::failing_variable_constraint`]).
    /// 4. Slot 26 (`glist`): the member list of a set g node gets the same function. The base function (0x5f0fd0)
    ///    gives null for the other classes. Measured with `gdb` in the generated wide model of seed 15376 (the first
    ///    drag): the members of the internal rigid set of a spline ask a DISTANCE and a PERPENDICULAR, which read the
    ///    direction of a fixed line in `measure_dimension` and in `pp_alignment_satisfied`.
    /// 5. Slot 124 (`numerical_g_node`): only `DCM2_numerical_g_node` gives itself. Then each record of the v array
    ///    (+64, +72) of its subdiagram (slot 125, `get_subdiagram`: +528) asks slot 107 of its v node
    ///    ([`Self::failing_numerical_constraints`]).
    ///
    /// `gdb` measured the CAD models of the seeds 1031, 3646, 4330, and 6361 (the census of 612 lines, task DC.1): the
    /// graph node is the node, only the bonds give calls of slot 107, each call gives 1, and each numerical node has the
    /// incremental bit. A spline (the type 5) asks its DEPENDENCE d nodes (the type 15) and the COINCIDENT of a point
    /// with a help parameter (the type 6, with the option 1). The calls give no callback.
    ///
    /// Measured with `gdb` in the CAD model of the seed 679 (`DCM_dynamic_evaluateg` at the log entry 884): a COINCIDENT
    /// of a point and an ellipse gives 0, thus `compute_incrementally` runs `compute_incremental_core` again, which
    /// solves the help parameter of the COINCIDENT one more time.
    ///
    /// # Panics
    ///
    /// For the panics of the measures.
    #[must_use]
    pub fn failing_constraints(&self, list: Id<crate::model::list::NodeList<GNode>>) -> bool {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let graph = self.my_set(g).unwrap_or(g);
            if self.g_nodes[graph].flags & G_INCREMENTAL != 0 {
                continue;
            }
            // The measures of a d node with a part child at an end (a geometry with no cache) read the part child,
            // thus each read calls the application. Measured with `gdb` in the CAD model of the seed 4984:
            // `failing_constraints` (0x435a7d) of a drag asks the PERPENDICULAR of two part children, and the original
            // reads the direction of each end in `measure_dimension` (0x415ebf, 0x415ed8), then in
            // `pp_alignment_satisfied` (0x85bea4, 0x85bed1).
            if self.failing_bond_constraints(g) || self.failing_support_constraints(g) {
                return true;
            }
            if !self.system_node(g) && self.failing_variable_constraint(g) {
                return true;
            }
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members)
                && self.failing_constraints(members)
            {
                return true;
            }
            if self.failing_numerical_constraints(g) {
                return true;
            }
        }
        false
    }

    /// Step 5 of [`Self::failing_constraints`]: `true` if slot 107 (`satisfied(1, 1, 0)`) of the v node of a record of
    /// the v array of the subdiagram of the numerical node `g` is false. A node that is not numerical gives `false`.
    /// O(m) in the records, plus the measures.
    ///
    /// A d node uses [`Self::bond_d_node_satisfied`], an r node [`Self::r_node_satisfied`], and an e node
    /// [`Self::e_node_satisfied`]: `DCM2_e_node::satisfied` (0x45b5f0) reads its second argument only for the value 2.
    ///
    /// # Panics
    ///
    /// For the panics of the measures.
    #[must_use]
    pub fn failing_numerical_constraints(&self, g: Id<GNode>) -> bool {
        let Some(s) = self.g_nodes[g].subdiagram.as_deref() else {
            return false;
        };
        s.v_array().into_iter().any(|record| match record {
            crate::numeric::subdiagram::VRecord::V(super::nodes::VNode::D(d)) => !self.bond_d_node_satisfied(d),
            crate::numeric::subdiagram::VRecord::V(super::nodes::VNode::R(r)) => !self.r_node_satisfied(r),
            crate::numeric::subdiagram::VRecord::E(e) => !self.e_node_satisfied(e),
        })
    }

    /// Step 3 of [`Self::failing_constraints`] for the node `g`, after the test of slot 55 (`system(false)`): `true` if
    /// slot 107 (`satisfied(1, 1, 0)`) of the v node of the cf node of the variable of `g` is false. O(1), plus the
    /// measure.
    ///
    /// Slot 309 (`variable_g`) gives the node only for a `DCM2_variable_g_node`. `cf_of_variable_v` (0xb7c300) gives
    /// the cf node (+128) of `variable_v` (0xb7c0c0), and slot 107 of its v node (+56) follows (0x435ad7 thru
    /// 0x435aea). `variable_v` skips the e nodes, thus the v node is the d node of a dimension variable or of the
    /// variable of a chain, or the r node of a variable from `DCM_add_vr` (refer to `variable_g_v_node`). A free
    /// variable has no v node. The port does not read a v node of the rho variable of a conic.
    ///
    /// Measured with `gdb` in the CAD model of the seed 20646 (the second drag sub-step of `DCM_dynamic_evaluateg` at
    /// the step 1187): slot 107 of the DISTANCE d node of a variable gives 0 from 0x435aea, thus `compute_incrementally`
    /// runs `compute_incremental_core` again.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::bond_d_node_satisfied`] and [`Self::r_node_satisfied`].
    #[must_use]
    pub fn failing_variable_constraint(&self, g: Id<GNode>) -> bool {
        match self.variable_g_v_node(g) {
            Some((super::nodes::VNode::D(d), _)) => !self.bond_d_node_satisfied(d),
            Some((super::nodes::VNode::R(r), _)) => !self.r_node_satisfied(r),
            None => false,
        }
    }

    /// Step 1 of [`Self::failing_constraints`] for the node `g`: `true` if slot 107 (`satisfied(1, 1, 0)`) of the d
    /// node of an active bond (the first n of the list +168, from the head) is false. O(b) in the active bonds.
    ///
    /// A star d node (of a pattern, a symmetry, or a midpoint star) uses [`Self::star_satisfied`]. Each other d node,
    /// for example the internal PARALLEL or CONCENTRIC of a pattern node and its reference, uses
    /// [`Self::d_node_satisfied_option`] with the option 1. The second argument 1 acts only in the cases 6 (the
    /// parametric coincident) and 54 of `satisfied`, which the port does not have.
    ///
    /// # Panics
    ///
    /// For a d node class that overrides slot 107 (task B.4), and for the panics of the measures.
    #[must_use]
    pub fn failing_bond_constraints(&self, g: Id<GNode>) -> bool {
        self.active_bonds(g)
            .into_iter()
            .any(|h| !self.bond_d_node_satisfied(self.bonds[h].d_node))
    }

    /// Step 2 of [`Self::failing_constraints`] for the node `g`: `true` if slot 107 (`satisfied(1, 1, 0)`) of the d node
    /// (+56) of a support (the array +528 and its count +536) is false. O(s) in the supports.
    ///
    /// Only `DCM2_resolved_set` has its own slot 120 (`a_resolved_set`, 0x9136b0, true). Each other class of the port
    /// (the ladder set, the symmetric pair, the markers, the chains, the numerical node, and the plain node) has the
    /// base slot 120 (0x277290, false), thus the result is `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::bond_d_node_satisfied`].
    #[must_use]
    pub fn failing_support_constraints(&self, g: Id<GNode>) -> bool {
        let Some(set) = self.g_nodes[g].set.as_deref() else {
            return false;
        };
        set.supports
            .iter()
            .any(|&h| !self.bond_d_node_satisfied(self.bonds[h].d_node))
    }

    /// Slot 107 (`satisfied(1, 1, 0)`) of the d node `d` of a bond, as `failing_constraints` (0x4359f0) calls it. A
    /// star d node (of a pattern, a symmetry, or a midpoint star) uses [`Self::star_satisfied`]. Each other d node uses
    /// [`Self::d_node_satisfied_option`] with the option 1. O(1), plus the measure.
    ///
    /// # Panics
    ///
    /// For a d node class that overrides slot 107 (task B.4), and for the panics of the measures.
    #[must_use]
    pub fn bond_d_node_satisfied(&self, d: Id<DNode>) -> bool {
        let star =
            self.pattern_star_of_d(d).is_some() || self.symmetry_star_of_d(d).is_some() || self.star_of_d(d).is_some();
        if star {
            return self.star_satisfied(d);
        }
        self.stop_at_override(d, 107);
        self.d_node_satisfied_option(d, 1)
    }

    /// `DCM2_idimension_system::dragged_geometry_result(option, null, null, null, false)` (0x438550). O(n) in the
    /// drags.
    ///
    /// The first drag with [`Self::drag_failed`] gives `DCM_DRAG_FAILED`. With `DCM_DRAG_SPECIFIC` (1), each drag
    /// must also reach its target, from the first drag:
    ///
    /// - The types 0, 1, 8, and 9: [`Self::drag_transform_satisfied`] with the transform of the drag arrays (+2576).
    ///   The type 8 then also gets the radius test of the type 2, also after a failed transform test.
    /// - The type 2: |v − r| ≤ L, with v the value of the drag arrays (+2584), r slot 54 (`circle_radius(true)`), and
    ///   L the linear resolution (manager globals +88). The compare is `comisd` with `jbe` (0x4386a3), thus a NaN
    ///   passes.
    /// - The other types do not test.
    ///
    /// A drag that fails gives `DCM_DRAG_FAILED`. O(n) in the drags, plus the tests.
    ///
    /// # Panics
    ///
    /// For `DCM_DRAG_SPECIFIC` with the types 3 thru 6 (the ellipse radii, the offset distance, and the scale: task
    /// K.5), and where [`Self::drag_failed`] and [`Self::drag_transform_satisfied`] panic.
    #[must_use]
    pub fn dragged_geometry_result(&self, p: Id<Partition>, option: i32) -> DraggingResult {
        const SPECIFIC: i32 = 1;
        let arrays = &self.partitions[p].drag_arrays;
        let linear = self.globals.resolutions.linear;
        let radius_differs = |g: Id<GNode>, value: f64| {
            let r = self.bond_geometry(g).radius(&self.bond_globals().view);
            !jbe((value - r).abs(), linear)
        };
        for (i, (&g, &kind)) in arrays.nodes.iter().zip(&arrays.types).enumerate() {
            if self.drag_failed(g, kind) {
                return DraggingResult::Failed;
            }
            if option != SPECIFIC {
                continue;
            }
            let failed = match kind {
                0 | 1 | 8 | 9 => {
                    let transform_failed = !self.drag_transform_satisfied(g, &arrays.transforms[i]);
                    let radius_failed = kind == 8 && radius_differs(g, arrays.values[i]);
                    transform_failed || radius_failed
                }
                2 => radius_differs(g, arrays.values[i]),
                3..=6 => panic!(
                    "the test of DCM_DRAG_SPECIFIC of the drag type {kind} in dragged_geometry_result (0x438550) comes \
                     with task K.5"
                ),
                _ => false,
            };
            if failed {
                return DraggingResult::Failed;
            }
        }
        DraggingResult::Succeeded
    }

    /// `drag_transform_satisfied(g, T, option)` (0x438000): `true` if the node is at the target transform T of its
    /// drag. A, E, and L are the angular resolution, the relative tolerance, and the linear resolution of the manager
    /// globals (+96, +104, +88). O(1).
    ///
    /// 1. I is the inverse of T (`set_inverse(T, E)`), and S is `transform_from_start` (0x5b4a80): the slot of the
    ///    state of the geometry, with no composition. Then `S.apply(I, A, E, false)` gives S ∘ T⁻¹ in I.
    /// 2. I is the identity to A and L (`am_i_identity(L, A, E, l, false)`: the tolerances A and L): `true`.
    /// 3. Else a copy of the geometry (`DCM2_copy_geometry`, with the transforms of the geometry) gets S⁻¹, then T
    ///    (`apply_transform(…, false)`). The result is `DCM2_geometry::identical(G, copy, L, A, false)`.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric (`a_regenerated_parametric(false)`): the walk of `stack_all_dependees` and
    /// `set_transform_for_drag` of a copy come with task T.4.
    #[must_use]
    pub fn drag_transform_satisfied(&self, g: Id<GNode>, t: &Transform2d) -> bool {
        let r = self.globals.resolutions;
        let mut inverse = Transform2d::IDENTITY;
        inverse.set_inverse(t, r.relative);
        let start = self.geometry(g).slots.slots[self.globals.apply_state.slot()];
        start.compose_onto(&mut inverse, r.angular, r.relative, false);
        assert!(
            !self.a_regenerated_parametric(g, false),
            "the dependees of a regenerated parametric in drag_transform_satisfied (0x438000) come with task T.4"
        );
        if inverse.am_i_identity(r.angular, r.linear) {
            return true;
        }
        let mut back = Transform2d::IDENTITY;
        back.set_inverse(&start, r.relative);
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let mut copy = crate::construct::geometry::BondGeometry { copy: true, ..geometry };
        copy.apply_transform(&back, &view);
        copy.apply_transform(t, &view);
        super::failure::rig::identical(&geometry, &copy, r.linear, r.angular, &view)
    }

    /// `DCM2_g_node::drag_failed(type)` (0x431580). O(n·b) in the nodes of the walk, as [`Self::drag_radius`].
    ///
    /// 1. A node with a status of 10 or less (signed compare, measured in `c8_circle_tangent_lines`) gives `true`,
    ///    unless the node has a split parent (slot 48) and the status 1.
    /// 2. Each split child (`DCM2_g_node::child(i)`, from the index 0 until the null child) whose `drag_failed` is
    ///    `true` gives `true`.
    /// 3. The r node of `drag_radius(drag_radius_type(type))` (measured in `c8_radius_drag`): with no r node, or with
    ///    an r node whose radius bond is on the node itself, the result is `false`. Else the owner of the radius bond
    ///    becomes the node, and the loop starts again.
    #[must_use]
    pub fn drag_failed(&self, g: Id<GNode>, kind: i32) -> bool {
        let mut this = g;
        loop {
            if self.s_status(this) <= 10 && (self.split_parent(this).is_none() || self.s_status(this) != 1) {
                return true;
            }
            if let Some(children) = self.split_nodes.children.get(&this)
                && children.iter().any(|&child| self.drag_failed(child, kind))
            {
                return true;
            }
            let Some(r) = self.drag_radius(this, drag_radius_type(kind)) else {
                return false;
            };
            let owner = self.radius_bonds[self.r_nodes[r].bond].g_node;
            if owner == this {
                return false;
            }
            this = owner;
        }
    }

    /// `DCM2_idimension_system::reset_drag_and_move_arrays(a1)` (0x437ef0): the drag arrays go, and the count (+2552)
    /// becomes 0. The model changes of a move (+2664) go too.
    pub fn reset_drag_and_move_arrays(&mut self, p: Id<Partition>) {
        self.partitions[p].drag_arrays = super::drag_plan::DragArrays::default();
        self.partitions[p].model_changes = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::view::ApplyState;
    use crate::system::drag::Drag;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    fn system() -> (System<TestApp>, [Id<GNode>; 2], Id<Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let p = s.partition_of(g1);
        (s, [g1, g2], p)
    }

    fn drag(node: Id<GNode>) -> Drag {
        Drag {
            node,
            matrix: [[1.0, 0.0, 2.0], [0.0, 1.0, 3.0], [0.0, 0.0, 1.0]],
            value: 0.0,
            transformation: 0,
        }
    }

    #[test]
    fn the_jiggle_numbers_go_from_1_and_give_different_transforms() {
        let (mut s, [g1, g2], p) = system();
        s.prepare_drag(p, &[drag(g1), drag(g2)], 5).expect("no abort");
        let (t1, o1, _) = s.transform_for_jiggled_drag(p, g1, 0, 1, None).expect("a transform");
        let (t2, _, _) = s.transform_for_jiggled_drag(p, g1, 0, 2, None).expect("a transform");
        assert_ne!(t1, t2);
        assert!(o1 > 0.0);
        // Without a1, the jiggle applies the transform of the numbers 1 and 2 to slot 0 (the state 1).
        assert!(s.jiggle_dragged_geometries(p, false, false));
        assert_eq!(s.geometry(g1).slots.slots[0], t1);
        assert_eq!(s.geometry(g2).slots.slots[0], t2);
        s.reset_drag_and_move_arrays(p);
        assert!(!s.jiggle_dragged_geometries(p, false, false));
    }

    /// The point 1 at (1, 0) and the point 3 at (1, 0.1) are on the circle 2 at (0, 0) with the radius 1. The jiggle
    /// moves the point 1 by (1, 0), thus m is 1.
    #[test]
    fn set_scale_if_trf_too_big_limits_the_move_of_a_point_on_a_circle() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([1.0, 0.0])),
            (2, Shape::Circle([0.0, 0.0], 1.0)),
            (3, Shape::Point([1.0, 0.1])),
        ]);
        app.dimensions
            .extend([(4, (DType::Coincident, 0.0)), (5, (DType::Coincident, 0.0))]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let generator = PerturbationGenerator::new(&s.globals, 1.0, false);
        let mut t = Transform2d::IDENTITY;
        t.tx = 1.0;
        // With no COINCIDENT, the best value stays m, and 0.99·m is not more than m.
        assert_eq!(s.set_scale_if_trf_too_big(&generator, g[0], &t), None);
        s.add_d(AppPtr::from_addr(4), g[0], g[1]).expect("a COINCIDENT");
        // The radius gives 0.1·r. The point itself has the identity class 0 and the half distance 0, which L keeps
        // out.
        assert_eq!(s.set_scale_if_trf_too_big(&generator, g[0], &t), Some(0.1));
        s.add_d(AppPtr::from_addr(5), g[2], g[1]).expect("a COINCIDENT");
        // The second point on the circle gives half of its distance: 0.05.
        assert_eq!(s.set_scale_if_trf_too_big(&generator, g[0], &t), Some(0.05));
        // A circle, and a move that is not more than L, give no new size.
        assert_eq!(s.set_scale_if_trf_too_big(&generator, g[1], &t), None);
        assert_eq!(
            s.set_scale_if_trf_too_big(&generator, g[0], &Transform2d::IDENTITY),
            None
        );
        // The jiggle moves the point much less than 0.05, thus its size stays 1.
        let p = s.partition_of(g[0]);
        let (jiggled, _, _) = s.transform_for_jiggled_drag(p, g[0], 1, 1, None).expect("a transform");
        assert_eq!(jiggled, generator.make_transform1(Vec2::ZERO, 0.1));
    }

    #[test]
    fn the_jiggle_also_moves_the_drag_partner_of_a_circle() {
        let (mut s, _, _) = system();
        s.app.shapes.insert(3, Shape::Circle([2.0, 0.9], 0.8));
        let circle = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        let p = s.partition_of(circle);
        let mut translation = drag(circle);
        translation.transformation = 1;
        s.prepare_drag(p, &[translation], 5).expect("no abort");
        s.apply_drag(circle, 1);
        let partner = s.drag_partner(circle).expect("a point partner");
        let (t, _, _) = s
            .transform_for_jiggled_drag(p, circle, 1, 1, None)
            .expect("a transform");
        assert!(s.jiggle_dragged_geometries(p, false, false));
        let k = s.globals.apply_state.slot();
        assert_eq!(s.geometry(circle).slots.slots[k], t);
        assert_eq!(s.geometry(partner).slots.slots[k], t);
    }

    /// The circle 3 at (0.05, 0) with the radius 2.4 and a radius drag to 2.8, as in `c8_radius_drag`.
    fn radius_drag() -> (System<TestApp>, Id<GNode>, Id<Partition>) {
        let (mut s, _, _) = system();
        s.app.shapes.insert(3, Shape::Circle([0.05, 0.0], 2.4));
        let circle = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        let p = s.partition_of(circle);
        let radius = Drag {
            node: circle,
            matrix: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            value: 2.8,
            transformation: DRAG_RADIUS,
        };
        s.prepare_drag(p, &[radius], 5).expect("no abort");
        (s, circle, p)
    }

    #[test]
    fn the_jiggle_of_a_radius_drag_adds_the_offset_to_the_radius() {
        let (mut s, circle, p) = radius_drag();
        assert_eq!(s.partitions[p].drag_arrays.values, [2.8]);
        let (t, offset, _) = s
            .transform_for_jiggled_drag(p, circle, DRAG_RADIUS, 1, None)
            .expect("a transform");
        // Without a1, only the offset 1 of the slot of the state changes. T has no effect.
        assert!(s.jiggle_dragged_geometries(p, false, false));
        let k = s.globals.apply_state.slot();
        let slot = s.geometry(circle).slots.slots[k];
        assert_eq!((slot.tx, slot.ty), (0.0, 0.0));
        assert_eq!(slot.offset_1, (2.4 + offset) - 2.4);
        // With a1, the value goes into the r node of the drag.
        s.apply_drag(circle, DRAG_RADIUS);
        let r = s.drag_radius(circle, ConstraintKind::RADIUS).expect("the r node");
        let view = s.bond_globals().view;
        let expected = s.bond_geometry(circle).radius(&view) + offset;
        s.jiggle_radius(circle, DRAG_RADIUS, &t, offset, true);
        assert_eq!(s.r_nodes[r].data.value(), expected);
        assert_eq!(s.drag_status(circle), DRAG_TRANSFORMED);
        assert_eq!(s.g_nodes[circle].flags & G_INCREMENTAL, G_INCREMENTAL);
    }

    #[test]
    fn a_radius_drag_with_its_r_node_does_not_fail_and_resets_its_status() {
        let (mut s, circle, p) = radius_drag();
        s.apply_drag(circle, DRAG_RADIUS);
        s.set_g_status(circle, RESOLVED);
        assert!(!s.drag_failed(circle, DRAG_RADIUS));
        assert_eq!(s.dragged_geometry_result(p, 0), DraggingResult::Succeeded);
        s.reset_drag_status(circle, DRAG_RADIUS);
        assert_eq!(s.drag_status(circle), DRAG_RESET);
        s.set_g_status(circle, 10);
        assert!(s.drag_failed(circle, DRAG_RADIUS));
        assert_eq!(s.dragged_geometry_result(p, 0), DraggingResult::Failed);
    }

    #[test]
    fn reset_inversions_to_inter_copies_bit_1_into_bit_2_of_a_circle() {
        let (mut s, circle, p) = radius_drag();
        let point = s.partitions[p].drag_arrays.nodes[0];
        assert_eq!(point, circle);
        s.geometry_mut(circle).inversion_376 = 2;
        s.reset_inversions_to_inter(p);
        assert_eq!(s.geometry(circle).inversion_376, 6);
        s.geometry_mut(circle).inversion_376 = 5;
        s.reset_inversions_to_inter(p);
        assert_eq!(s.geometry(circle).inversion_376, 1);
    }

    #[test]
    fn set_drag_transform_writes_the_slot_of_the_state_and_the_position() {
        let (mut s, [g1, _], p) = system();
        s.prepare_drag(p, &[drag(g1)], 5).expect("no abort");
        s.globals.apply_state = ApplyState(2);
        s.set_g_status(g1, RESOLVED);
        let t = s.partitions[p].drag_arrays.transforms[0];
        s.set_drag_transform(g1, 0, &t, None, true);
        assert_eq!(s.geometry(g1).slots.slots[2], t);
        assert_ne!(s.g_nodes[g1].flags & G_INCREMENTAL, 0);
        let data = s.g_nodes[g1].drag.expect("the drag data");
        assert_eq!(
            (data.status, data.position.x, data.position.y),
            (DRAG_TRANSFORMED, 2.0, 3.0)
        );
        // A node that is not resolved keeps its slot.
        let (mut s, [g1, _], p) = system();
        s.prepare_drag(p, &[drag(g1)], 5).expect("no abort");
        s.globals.apply_state = ApplyState(2);
        s.set_drag_transform(g1, 0, &t, None, true);
        assert_eq!(s.geometry(g1).slots.slots[2], Transform2d::IDENTITY);
    }

    #[test]
    fn the_drag_of_the_centre_of_a_circular_pattern_moves_the_pattern_node_with_a_patterned_constraint() {
        let (mut s, [g1, _], p) = system();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g1).expect("a circular pattern");
        s.initialise_g_node(p, pattern);
        s.prepare_drag(p, &[drag(g1)], 5).expect("no abort");
        s.globals.apply_state = ApplyState(2);
        s.set_g_status(g1, RESOLVED);
        let t = s.partitions[p].drag_arrays.transforms[0];
        s.set_drag_transform(g1, 0, &t, None, true);
        assert_eq!(
            s.geometry(pattern).slots.slots[2],
            Transform2d::IDENTITY,
            "no PATTERNED constraint"
        );
        assert_eq!(s.g_nodes[pattern].flags & G_INCREMENTAL, 0);
        s.partitions[p].global_data.patterned = 1;
        s.set_drag_transform(g1, 0, &t, None, true);
        assert_eq!(s.geometry(pattern).slots.slots[2], t);
        assert_ne!(s.g_nodes[pattern].flags & G_INCREMENTAL, 0);
    }

    #[test]
    fn set_incrementals_marks_and_clears_the_resolved_list() {
        let (mut s, [g1, g2], p) = system();
        let resolved = s.partitions[p].resolved;
        for g in [g1, g2] {
            crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
        }
        s.set_incrementals(p, true);
        assert!([g1, g2].iter().all(|&g| s.g_nodes[g].flags & G_INCREMENTAL != 0));
        s.set_incrementals(p, false);
        assert!([g1, g2].iter().all(|&g| s.g_nodes[g].flags & G_INCREMENTAL == 0));
    }

    #[test]
    fn the_dragging_result_fails_for_a_node_that_is_not_resolved() {
        let (mut s, [g1, _], p) = system();
        s.prepare_drag(p, &[drag(g1)], 5).expect("no abort");
        s.set_g_status(g1, 10);
        assert_eq!(s.dragged_geometry_result(p, 0), DraggingResult::Failed);
        s.set_g_status(g1, RESOLVED);
        assert_eq!(s.dragged_geometry_result(p, 0), DraggingResult::Succeeded);
        assert!(!s.failing_non_incremental_constraints(p));
        s.set_incremental_status(p, incremental::COMPLETE);
        assert!(!s.failing_non_incremental_constraints(p));
    }

    #[test]
    fn the_incremental_core_of_an_empty_plan_is_true() {
        let (mut s, _, p) = system();
        assert!(s.compute_incremental_core(p));
        assert!(s.compute_incrementally(p));
    }

    #[test]
    fn a_point_with_no_bond_has_no_splitting_equivalent() {
        let (s, [g1, g2], _) = system();
        assert_eq!(s.collect_splitting_equivalent(g1), vec![g1]);
        assert_eq!(s.collect_splitting_equivalent(g2), vec![g2]);
    }
}
