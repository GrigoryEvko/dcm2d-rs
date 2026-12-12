//! The constraint objects of `DCM2_constrained_to_excited` (`DCM2_cte_constraint` and its classes, package P089) and
//! their measure `DCM2_cte_constraint::unsatisfied` (0x4a7f80 and 0x4a6400).
//!
//! # What the port has
//!
//! - `DCM2_cte_tch_constraint` (constructor 0x4a8df0, vtable 0xdcd608) of a bond item: the d node (slot 30,
//!   0x498f50), the compute class (slot 34, 0x498f60), the support class (slot 36, 0x498f70), the support2 class (slot
//!   38, 0x49ab90), and their g nodes (slots 35, 37, and 39). The slots are the vtable offsets 240 thru 312 divided by
//!   8, read with `gdb` on the vtable.
//! - `unsatisfied(g)` (0x4a7f80) and `unsatisfied(i, g)` (0x4a6400) of a constraint with a d node, with
//!   `DCM2_cte_prepare_root` (0x4a0270) and the plain d node case of `DCM2_cte_prepare_value::set_value` (0x4a0030).
//!
//! The other constraint classes (`DCM2_cte_h_constraint`, `DCM2_cte_equivalence_constraint`, and
//! `DCM2_cte_rigid_constraint`) are named stops where the analysis makes them. The case of `unsatisfied(i, g)` with no
//! d node is for these classes only.
//!
//! # Help points
//!
//! `restore_help_data(i)` (slot 48, 0x499a10) of a tch constraint gives `true` if one of the two bond items has a
//! help point of the copy `i` (`DCM2_tc_h_node::restore_help_point`). Only `store_help_data` (slot 47, 0x499dd0)
//! keeps them, and only the solve leaves of `class_defined` call it, which the port does not have. Thus the port gives
//! `false`, and the port of `class_defined` must add the help points of the items.
//!
//! # The measure
//!
//! Measured with `gdb` on the original in the `feat` model of the seed 1322 (size 12): 79 entries of
//! `detect_contradictions`, 100 calls of `unsatisfied(g)` in the walk of the fixed classes, each with the copies 0, 1,
//! and 2 (36 PERPENDICULAR and 64 COINCIDENT d nodes). In each of the 300 calls of `unsatisfied(i, g)`, the two moves
//! give 1, `restore_help_data` gives 0, `set_value(d)` gives 1, and slot 107 with the option 0 gives 1. Thus each
//! result is 0, and no class gets `force_contradicted`.

use dcm_frustum::app::Application;

use super::Excited;
use super::defined::core_stop;
use crate::model::arena::Id;
use crate::model::view::TransformSlots;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use crate::system::type_classes::equivalent::GeoView;
use crate::system::type_classes::{FcState, GComp, TcItem, TypeClass};

/// A g node, its class, and the view of the copy of the constrained geometry of the class
type MovedEnd = (Id<GNode>, Id<TypeClass>, GeoView);

/// The types (+236) whose constraint `unsatisfied` does not measure (the result 2): 15 and 17, and the bits of
/// 0x13F840000400001 from the type 24 (24, 46, 66, 71 thru 77, and 80)
const UNMEASURED_TYPES: [i32; 13] = [15, 17, 24, 46, 66, 71, 72, 73, 74, 75, 76, 77, 80];
/// The type bits (+28) of a support2 geometry whose transform `unsatisfied` keeps (slot 341, `save_transform`)
const SAVED_SUPPORT2_TYPES: u32 = 0x58F_C7FF;
/// The `DCM_alignment` values of `DCM2_g_node::relative_alignment` that give a root: ALIGN and ANTI_ALIGN
const ALIGN: i32 = 2;
/// `DCM_ANTI_ALIGN`
const ANTI_ALIGN: i32 = 3;
/// `DCM_ALIGNMENT_CURRENT`: `DCM2_cte_prepare_root` acts only for an alignment above it
const ALIGNMENT_CURRENT: i32 = 1;
/// The bits of the flag word of the dimension data (+120) that `DCM2_preserve_base_root_information` (0x2b6f20) keeps
const KEPT_ROOT_BITS: u32 = 0x2_0000 | 0x4_0000 | 0x1_0000 | 0x10;

/// A `DCM2_cte_constraint` of the list +13984 of the analysis.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum CteConstraint {
    /// A `DCM2_cte_tch_constraint` (0x4a8df0) of the bond item (+408)
    Tch(Id<TcItem>),
}

/// The roots that `DCM2_preserve_full_root_information` (0x43a750) keeps: the two circle roots (+240 and +244), the two
/// roots of the dimension data, and the bits [`KEPT_ROOT_BITS`] of its flag word.
#[derive(Clone, Copy, Debug)]
struct KeptRoots {
    /// The d node
    d: Id<DNode>,
    /// The circle roots of the chiralities 0 and 1
    circle_roots: [i32; 2],
    /// The roots of the dimension data
    roots: [i32; 2],
    /// The kept bits of the flag word of the dimension data
    bits: u32,
}

/// The kept transform of one g node: slot 341 (`save_transform`) and slot 342 (`restore_transform`).
#[derive(Clone, Copy, Debug)]
struct KeptTransform {
    /// The g node
    g: Id<GNode>,
    /// The five transform slots of the geometry
    slots: TransformSlots,
    /// The inversion flag word +376 of the geometry
    inversion: u32,
}

/// `DCM2_circle_root_from_alignment(a)` (0x85b430): the table `CSWTCH_391` (0xba3910) for the alignments 2 thru 5,
/// else −1. O(1).
const fn circle_root_from_alignment(a: i32) -> i32 {
    match a {
        2 | 5 => 1,
        3 => 2,
        4 => 3,
        _ => -1,
    }
}

/// `true` if the mask `kind` of a types table has the two bits 0x201 or a bit of 0x7000: the option 1 of slot 107 in
/// `unsatisfied(i, g)` (0x4a6400). O(1).
const fn satisfied_option_kind(kind: GComp) -> bool {
    kind.0 & 0x201 == 0x201 || kind.0 & 0x7000 != 0
}

impl<F: Application> System<F> {
    /// Slot 30 (`dnode`, 0x498f50) of a constraint: the d node of the bond of the item. O(1).
    pub(super) fn cte_dnode(&self, k: CteConstraint) -> Id<DNode> {
        let CteConstraint::Tch(item) = k;
        self.bonds[self.type_classes.items[item].bond].d_node
    }

    /// Slot 34 (`compute_class`, 0x498f60): the class of the item. O(1).
    pub(super) fn cte_compute_class(&self, k: CteConstraint) -> Id<TypeClass> {
        let CteConstraint::Tch(item) = k;
        self.type_classes.items[item].class
    }

    /// Slot 36 (`support_class`, 0x498f70): the class of the partner item (+80). O(1).
    pub(super) fn cte_support_class(&self, k: CteConstraint) -> Id<TypeClass> {
        let CteConstraint::Tch(item) = k;
        self.excited_partner_class(item)
    }

    /// Slot 35 (`compute_gnode`, 0x499970): the g node of the bond of the item. O(1).
    fn cte_compute_gnode(&self, k: CteConstraint) -> Id<GNode> {
        let CteConstraint::Tch(item) = k;
        self.bonds[self.type_classes.items[item].bond].g_node
    }

    /// Slot 37 (`support_gnode`, 0x4999c0): the g node of the bond of the partner item. O(1).
    ///
    /// # Panics
    ///
    /// For an item with no partner.
    fn cte_support_gnode(&self, k: CteConstraint) -> Id<GNode> {
        let CteConstraint::Tch(item) = k;
        let partner = self.type_classes.items[item]
            .partner
            .expect("support_gnode (0x4999c0) reads the partner item (+80)");
        self.bonds[self.type_classes.items[partner].bond].g_node
    }

    /// Slot 39 (`support2_gnode`, 0x499d20): for a d node with a star (slot 279), the g node of the first bond (+120)
    /// of the third star d node (+544), else `None`. O(1).
    fn cte_support2_gnode(&self, k: CteConstraint) -> Option<Id<GNode>> {
        let star = self.star_of_d(self.cte_dnode(k))?;
        let third = self.star_d_nodes(star)[2];
        Some(self.bonds[self.d_nodes[third].bonds[0]].g_node)
    }

    /// Slot 38 (`support2_class`, 0x49ab90): for a d node with a star (slot 279), the class of the third node. A star
    /// with no rigid star (slot 131) gives `DCM2_h_node::type_class` of the first bond of the third star d node. A
    /// rigid star gives the class of the g node of that bond (slot 334) for `g_comp_third` in the modes 0 thru 5,
    /// else for the component 0. A d node with no star gives `None`. O(1).
    pub(super) fn cte_support2_class(&self, x: &Excited, k: CteConstraint) -> Option<Id<TypeClass>> {
        let star = self.star_of_d(self.cte_dnode(k))?;
        let h3 = self.d_nodes[self.star_d_nodes(star)[2]].bonds[0];
        if self.g_nodes[star].rigid_star.is_none() {
            return self.bond_type_class(h3, x.tt);
        }
        let comp = if x.mode <= 5 {
            self.rigid_star_g_comp_third(star)
        } else {
            GComp::NONE
        };
        self.type_classes.type_class(self.bonds[h3].g_node, comp, x.tt)
    }

    /// `DCM2_cte_constraint::unsatisfied(g)` (0x4a7f80) of the constraint `k` with the component `g` of the class of
    /// the walk: 0 for a satisfied constraint, 1 for a violated one, and 2 if the analysis cannot tell. O(1) plus the
    /// measures.
    ///
    /// A d node (slot 30) whose slot 82 (`renormalised`, [`Self::d_directed`]) is `true` gives 2, and so does a type
    /// of [`UNMEASURED_TYPES`]. Else the first result that is not 0 of `unsatisfied(i, g)` for the copies i = 0, 1, 2
    /// ([`Self::cte_unsatisfied_copy`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::cte_unsatisfied_copy`].
    pub(super) fn cte_unsatisfied(&mut self, x: &Excited, k: CteConstraint, g: GComp) -> i32 {
        let d = self.cte_dnode(k);
        if self.d_directed(d) || UNMEASURED_TYPES.contains(&self.d_nodes[d].kind.0) {
            return 2;
        }
        (0..3)
            .map(|i| self.cte_unsatisfied_copy(x, k, i, g))
            .find(|&r| r != 0)
            .unwrap_or(0)
    }

    /// `DCM2_cte_constraint::unsatisfied(i, g)` (0x4a6400) of a constraint with a d node, for the copy `i` of the
    /// constrained geometries of its classes. The result is as for [`Self::cte_unsatisfied`]. O(1) plus the measure.
    ///
    /// With g1, g2, and g3 the compute, the support, and the support2 g nodes (slots 35, 37, and 39), and the views
    /// V1, V2, and V3 of the copy `i` of the constrained geometries of the compute, the support, and the support2
    /// classes. The three copies of a fixed class are the same view ([`Self::class_copy`]): the constructor 0x302ca0
    /// fills +72, +88, and +104 from one copy. The views are made first, as the original keeps them before the
    /// moves. `force_contradicted` changes only the state of a class, thus a fixed class of an earlier violated
    /// constraint (the state 5) keeps its copies. The port defines no class in the state 2 yet (`class_defined`
    /// gives `false` or stops), thus each class with the state 5 here was fixed.
    ///
    /// 1. A type of [`UNMEASURED_TYPES`] gives 2. Two equal g nodes of g1, g2, and g3 give 2.
    /// 2. `DCM2_preserve_full_root_information(d)` and `DCM2_save_transforms(g1, g2)` ([`Self::save_transforms`]).
    ///    A g3 whose type bit (+28) has a bit of [`SAVED_SUPPORT2_TYPES`] keeps its transform (slot 341).
    /// 3. The root r1 of g1 to the g node G1 of the constrained geometry of the compute class (+48): 0 if g1 or G1 is
    ///    not directed, else 1 for ALIGN, 2 for ANTI_ALIGN, and −1 for the other alignments. The root r2 of g2 to G2
    ///    of the support class, with 2 for the other alignments. Then r1 = −1 gives 2.
    /// 4. `transform_to_coincide(g1, V1, kind of the compute class, r1)` ([`Self::node_transform_to_coincide`]),
    ///    then the same for g2 and V2: `false` gives 2. An inverted V1 or V2 (slot 26) gives
    ///    `DCM2_dynamic_root_update(d)` ([`Self::d_dynamic_root_update`]).
    /// 5. With g3: its root r3 to G3 as r2 (the other alignments give 2), then the move of g3 onto V3.
    /// 6. `restore_help_data(i)` (slot 48) is `false` in the port (refer to the module). Then the option of slot 107
    ///    is 1 in the modes other than 4 and 5 if the kind of the compute class or of the support class has the two
    ///    bits 0x201 or a bit of 0x7000, else 0.
    /// 7. `DCM2_cte_prepare_root(d, null, mode)` ([`Self::cte_prepare_root`]) and `DCM2_cte_prepare_value`: a plain
    ///    d node whose slot 145 (`non_rigid_value`) is `true` reads the object +32 of the analysis, which is the
    ///    object +3280 of the system (null in the port), and gives 0, thus the result 2. Each other plain d node keeps
    ///    its value.
    /// 8. A d node with a rigid star (slot 280) asks slot 373 of the star (task K.5). Else the result is 0 if slot 107
    ///    (`satisfied(option, 0, false)`, [`Self::d_node_satisfied_option`]) is `true`, else 1.
    ///
    /// The destructors then restore the root of step 7, the transform of g3, the transforms of g1 and g2, and the
    /// roots of step 2, in this sequence. Each early result restores the same.
    ///
    /// # Panics
    ///
    /// For a class in the state 1 or 2 (the three copies of its constrained geometry), for a d node with a variable or
    /// an equal distance (`DCM2_cte_prepare_value::set_value`, 0x49ff60 and the equal size of 0x4a0030), for a rigid
    /// star, and for the errors of the moves and of the views (task K.5).
    fn cte_unsatisfied_copy(&mut self, x: &Excited, k: CteConstraint, i: usize, g: GComp) -> i32 {
        let d = self.cte_dnode(k);
        if UNMEASURED_TYPES.contains(&self.d_nodes[d].kind.0) {
            return 2;
        }
        let compute = self.cte_compute_class(k);
        let support = self.cte_support_class(k);
        let support2 = self.cte_support2_class(x, k);
        if let Some(c) = [Some(compute), Some(support), support2]
            .into_iter()
            .flatten()
            .find(|&c| {
                matches!(
                    self.type_classes.classes[c].state,
                    FcState::Defined | FcState::PartiallyDefined
                )
            })
        {
            core_stop(
                &format!(
                    "the copy {i} of a class in the state {:?} in DCM2_cte_constraint::unsatisfied",
                    self.type_classes.classes[c].state
                ),
                0x4a_6400,
            );
        }
        let view = |s: &Self, c: Id<TypeClass>| {
            s.class_copy(c)
                .unwrap_or_else(|reason| panic!("the copy {i} of unsatisfied (0x4a6400): {reason} (task K.5)"))
        };
        let v1 = view(self, compute);
        let v2 = view(self, support);
        let v3 = support2.map(|c| view(self, c));
        let (g1, g2, g3) = (
            self.cte_compute_gnode(k),
            self.cte_support_gnode(k),
            self.cte_support2_gnode(k),
        );
        if g1 == g2 || Some(g1) == g3 || Some(g2) == g3 {
            return 2;
        }
        let roots = self.keep_roots(d);
        let saved = self
            .save_transforms(g1, g2)
            .unwrap_or_else(|reason| panic!("unsatisfied (0x4a6400): {reason} (task K.5)"));
        let kept3 = g3
            .filter(|&n| self.geometry(n).type_bit & SAVED_SUPPORT2_TYPES != 0)
            .map(|n| {
                let geometry = self.geometry(n);
                KeptTransform {
                    g: n,
                    slots: geometry.slots,
                    inversion: geometry.inversion_376,
                }
            });
        let third = match (g3, support2, v3) {
            (Some(n), Some(c), Some(v)) => Some((n, c, v)),
            _ => None,
        };
        let result = self.cte_measure_moved(x, k, i, g, [(g1, compute, v1), (g2, support, v2)], third);
        if let Some(kept) = kept3 {
            let geometry = self.geometry_mut(kept.g);
            geometry.slots = kept.slots;
            geometry.inversion_376 = kept.inversion;
        }
        self.restore_transforms(&saved);
        self.restore_roots(&roots);
        result
    }

    /// The steps 3 thru 8 of [`Self::cte_unsatisfied_copy`] with the kept transforms: the moves of g1, g2, and g3
    /// onto their views, then the measure. The caller restores the transforms and the roots. O(1) plus the measure.
    fn cte_measure_moved(
        &mut self,
        x: &Excited,
        k: CteConstraint,
        i: usize,
        g: GComp,
        ends: [MovedEnd; 2],
        third: Option<MovedEnd>,
    ) -> i32 {
        let d = self.cte_dnode(k);
        let [(g1, compute, v1), (g2, support, v2)] = ends;
        let r1 = self.cte_root(g1, compute);
        let r2 = self.cte_root(g2, support);
        let (Some(r1), Some(r2)) = (r1, r2) else {
            return 2;
        };
        let compute_kind = self.type_classes.classes[compute].kind();
        let support_kind = self.type_classes.classes[support].kind();
        let moved = |s: &mut Self, n: Id<GNode>, v: &GeoView, kind: GComp, root: i32| {
            s.node_transform_to_coincide(n, v, kind, root)
                .unwrap_or_else(|reason| panic!("transform_to_coincide in unsatisfied (0x4a6400): {reason} (task K.5)"))
        };
        if !moved(self, g1, &v1, compute_kind, r1) || !moved(self, g2, &v2, support_kind, r2) {
            return 2;
        }
        if v1.inverted() || v2.inverted() {
            self.d_dynamic_root_update(d);
        }
        if let Some((g3, support2, v3)) = third {
            let Some(r3) = self.cte_root(g3, support2) else {
                return 2;
            };
            let kind = self.type_classes.classes[support2].kind();
            if !moved(self, g3, &v3, kind, r3) {
                return 2;
            }
        }
        let option = i32::from(
            !matches!(x.mode, 4 | 5) && (satisfied_option_kind(compute_kind) || satisfied_option_kind(support_kind)),
        );
        let prepared = self.cte_prepare_root(x, d);
        let result = self.cte_satisfied_with_value(k, i, g, option);
        if let Some(roots) = prepared {
            self.restore_roots(&roots);
        }
        result
    }

    /// The steps 7 and 8 of [`Self::cte_unsatisfied_copy`] after `DCM2_cte_prepare_root`: the value of the d node of
    /// the copy `i`, then the measure. O(1) plus the measure.
    ///
    /// # Panics
    ///
    /// For a d node with a variable or an equal distance, and for a rigid star (task K.5).
    fn cte_satisfied_with_value(&self, k: CteConstraint, i: usize, g: GComp, option: i32) -> i32 {
        let d = self.cte_dnode(k);
        if self.variable_of_dimension(d).is_some() {
            core_stop(
                &format!("DCM2_cte_prepare_value::set_value of a variable for the copy {i} in unsatisfied"),
                0x49_ff60,
            );
        }
        if self.excited_equal_dist(d).is_some() {
            core_stop(
                &format!("DCM2_cte_prepare_value::set_value of an equal distance for the copy {i} in unsatisfied"),
                0x4a_0030,
            );
        }
        if self.non_rigid_value(d) {
            return 2;
        }
        if self.excited_rigid_star_of_d(d).is_some() {
            core_stop(
                &format!(
                    "slot 373 of the rigid star of the component {} in DCM2_cte_constraint::unsatisfied",
                    g.0
                ),
                0x4a_6400,
            );
        }
        i32::from(!self.d_node_satisfied_option(d, option))
    }

    /// The root of the g node `n` to the g node G of the constrained geometry of the class `c` in
    /// [`Self::cte_unsatisfied_copy`]: `Some(0)` if `n` or G is not directed, else `Some(1)` for ALIGN, `Some(2)` for
    /// ANTI_ALIGN, and `None` for the other alignments. O(1).
    ///
    /// # Panics
    ///
    /// For a class with no constrained geometry, and for the errors of [`Self::relative_alignment`].
    fn cte_root(&self, n: Id<GNode>, c: Id<TypeClass>) -> Option<i32> {
        let class = &self.type_classes.classes[c];
        let other = class
            .constrained_geometry
            .expect("unsatisfied (0x4a6400) reads the constrained geometry of a class (+48)");
        if !self.directed(n) || !self.directed(other) {
            return Some(0);
        }
        let alignment = self
            .relative_alignment(class.partition, class.tt, n, other)
            .unwrap_or_else(|reason| panic!("{reason} in unsatisfied (0x4a6400)"));
        match alignment {
            ALIGN => Some(1),
            ANTI_ALIGN => Some(2),
            _ => None,
        }
    }

    /// `DCM2_cte_prepare_root(d, null, mode)` (0x4a0270): a PARALLEL or a PERPENDICULAR (+236 is 4 or 5) in a mode
    /// other than 3 and 4 gets the circle root (chirality 1) of the alignment of the g nodes of its two bonds
    /// (`DCM2_g_node::relative_alignment`), if the alignment is above CURRENT and the root is different. The original
    /// keeps the roots first (`DCM2_preserve_full_root_information`), and the destructor writes them back: the result
    /// is the kept roots, or `None` with no write. O(1).
    ///
    /// The write is `DCM2_d_node::set_circle_root(r)` (0x405c60): +244 gets r unless the root lock (bit 7 of the
    /// dimension data +122) holds a different value.
    ///
    /// # Panics
    ///
    /// For the errors of [`Self::relative_alignment`].
    fn cte_prepare_root(&mut self, x: &Excited, d: Id<DNode>) -> Option<KeptRoots> {
        if !matches!(self.d_nodes[d].kind.0, 4 | 5) || matches!(x.mode, 3 | 4) {
            return None;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (a, b) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let alignment = self
            .relative_alignment(self.partition_of(a), x.tt, a, b)
            .unwrap_or_else(|reason| panic!("{reason} in DCM2_cte_prepare_root (0x4a0270)"));
        if alignment <= ALIGNMENT_CURRENT {
            return None;
        }
        let root = circle_root_from_alignment(alignment);
        if self.d_nodes[d].circle_roots[1] == root {
            return None;
        }
        let kept = self.keep_roots(d);
        self.set_circle_root_to(d, root, true, 1);
        Some(kept)
    }

    /// `DCM2_preserve_full_root_information(d)` (0x43a750): the roots of `d` and the bits [`KEPT_ROOT_BITS`] of its
    /// dimension data. O(1).
    fn keep_roots(&self, d: Id<DNode>) -> KeptRoots {
        let node = &self.d_nodes[d];
        KeptRoots {
            d,
            circle_roots: node.circle_roots,
            roots: node.data.roots,
            bits: node.data.flags & KEPT_ROOT_BITS,
        }
    }

    /// The destructor of `DCM2_preserve_full_root_information` (0x43a7c0, and 0x2b6fd0 of its base): the circle roots
    /// of the chiralities 0 and 1 (`set_circle_root(r, b, ch)`, 0x405b40), the roots of the dimension data
    /// (`set_root`), then the kept bits. `b` is the byte g2 globals +138, which limits the writes. O(1).
    fn restore_roots(&mut self, kept: &KeptRoots) {
        let apply = self.globals.root_writes;
        self.set_circle_root_to(kept.d, kept.circle_roots[0], apply, 0);
        self.set_circle_root_to(kept.d, kept.circle_roots[1], apply, 1);
        let data = &mut self.d_nodes[kept.d].data;
        data.set_root(kept.roots[0], apply, 0);
        data.set_root(kept.roots[1], apply, 1);
        data.flags = (data.flags & !KEPT_ROOT_BITS) | kept.bits;
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;

    use super::super::Excited;
    use super::{CteConstraint, circle_root_from_alignment, satisfied_option_kind};
    use crate::model::arena::Id;
    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::TestApp;
    use crate::system::type_classes::make::tests::with_classes;
    use crate::system::type_classes::{FcState, GComp, TypeClass};

    /// The model of `p4_relative_transform` with the classes: the two ends of the first bond of the point 7 become
    /// lines along (1, 0) and `second`, each in its own fixed direction class and direction alignment class, and the
    /// d node of the bond becomes a PERPENDICULAR with a pair of bond items. The result is the system, the item of the
    /// first line, and the two classes.
    fn two_fixed_lines(second: Vec2) -> (System<TestApp>, CteConstraint, [Id<TypeClass>; 2]) {
        let (mut s, g, _, _) = with_classes();
        let main = s.main;
        let h = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[6]].bonds)[0];
        let d = s.bonds[h].d_node;
        s.d_nodes[d].kind = ConstraintKind(5);
        let [h1, h2] = s.d_nodes[d].bonds;
        let lines: [Id<GNode>; 2] = [h1, h2].map(|b| s.bonds[b].g_node);
        let mut classes = Vec::new();
        for (x, direction) in lines.into_iter().zip([Vec2::new(1.0, 0.0), second]) {
            let geometry = s.geometry_mut(x);
            geometry.kind = GeometryKind::LINE;
            geometry.cached = Some(GeometryValue::Line {
                point: Vec2::new(0.0, 0.0),
                direction,
            });
            s.make_new_type_class(main, x, GComp::DIRECTION, 0);
            s.make_new_direction_alignment_class(main, x, 0);
            let c = s
                .type_classes
                .type_class(x, GComp::DIRECTION, 0)
                .expect("a direction class");
            s.type_classes.classes[c].state = FcState::Fixed;
            s.type_classes.classes[c].constrained_geometry = Some(x);
            classes.push(c);
        }
        let x = s.insert_tc_item(classes[0], h1, None);
        let y = s.insert_tc_item(classes[1], h2, None);
        s.type_classes.items[x].partner = Some(y);
        s.type_classes.items[y].partner = Some(x);
        s.type_classes.bond_items.insert((h1, 0), x);
        s.type_classes.bond_items.insert((h2, 0), y);
        (s, CteConstraint::Tch(x), [classes[0], classes[1]])
    }

    /// The path of the 300 calls of `unsatisfied(i, g)` in the `feat` model 1322 (measured with `gdb`): each line
    /// moves onto the copy of its own fixed class (`transform_to_coincide` gives 1 with the root 1 of ALIGN),
    /// `restore_help_data` gives 0, `set_value` of the rigid PERPENDICULAR gives 1, and slot 107 with the option 0
    /// decides. Two perpendicular lines give 0, and the moves leave the transforms as they were.
    #[test]
    fn a_satisfied_perpendicular_of_two_fixed_lines_gives_0() {
        let (mut s, k, [a, b]) = two_fixed_lines(Vec2::new(0.0, 1.0));
        let x = Excited::new(0, 0);
        assert_eq!(s.cte_compute_class(k), a);
        assert_eq!(s.cte_support_class(k), b);
        assert_eq!(s.cte_support2_class(&x, k), None, "a d node with no star");
        let line = s.cte_compute_gnode(k);
        let before = s.geometry(line).slots;
        assert_eq!(s.cte_unsatisfied(&x, k, GComp::DIRECTION), 0);
        assert_eq!(s.geometry(line).slots, before);
    }

    /// Two fixed lines that are not perpendicular violate the PERPENDICULAR: `unsatisfied` gives 1, and
    /// `detect_contradictions` of the two fixed classes gives the two classes the state 5 and sets the byte +13976.
    #[test]
    fn a_violated_perpendicular_contradicts_the_two_classes() {
        let (mut s, k, [a, b]) = two_fixed_lines(Vec2::new(0.6, 0.8));
        let mut x = Excited::new(0, 0);
        assert_eq!(s.cte_unsatisfied(&x, k, GComp::DIRECTION), 1);
        x.fixed.push(a);
        x.fixed.push(b);
        s.excited_detect_contradictions(&mut x);
        assert!(x.stops[0]);
        assert_eq!(s.type_classes.classes[a].state, FcState::Contradicted);
        assert_eq!(s.type_classes.classes[b].state, FcState::Contradicted);
    }

    /// `DCM2_circle_root_from_alignment` reads `CSWTCH_391` (0xba3910: 1, 2, 3, 1) for the alignments 2 thru 5.
    #[test]
    fn the_circle_root_of_an_alignment_reads_the_table() {
        assert_eq!(
            [0, 1, 2, 3, 4, 5, 6].map(circle_root_from_alignment),
            [-1, -1, 1, 2, 3, 1, -1]
        );
    }

    /// The option 1 of slot 107 needs both bits 0x201 (the kind 519) or a bit of 0x7000. A line (0x401) has no bit
    /// 0x200.
    #[test]
    fn the_option_of_slot_107_needs_the_bits_0x201_or_a_bit_of_0x7000() {
        assert!(satisfied_option_kind(GComp(519)));
        assert!(!satisfied_option_kind(GComp::LINE));
        assert!(!satisfied_option_kind(GComp::DIRECTION));
        assert!(!satisfied_option_kind(GComp::POSITION));
        assert!(satisfied_option_kind(GComp(0x1000)));
    }
}
