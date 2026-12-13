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
//! - `DCM2_cte_h_constraint` (constructor 0x4a8f90, vtable 0xdcd7a0) of a bond of a star d node ([`HConstraint`],
//!   task C.1pt) and `DCM2_cte_equivalence_constraint` (0x4a9140).
//!
//! - `DCM2_cte_rigid_constraint` (constructor 0x4a9520, vtable 0xdcdad0) of `make_implied_angle` ([`RigidConstraint`],
//!   task C.1qi). `make_angle_from_rigid` and `line_distance_to_line` are named stops where they make one.
//!
//! The case of `unsatisfied(i, g)` with no d node is for the equivalence and the rigid constraints only.
//!
//! Measured with `gdb` on the original in the `feat` models of the seeds 10, 48, and 58 (size 12): each h constraint
//! (144, 96, and 56) has a d node of the type 71 (`T_VALUE`), thus `unsatisfied(g)` gives 2 with no measure.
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
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::transform::Transform2d;
use crate::model::view::TransformSlots;
use crate::numeric::identity::ParallelMode;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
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
    /// A `DCM2_cte_equivalence_constraint` (0x4a9140)
    Equivalence(EquivalenceConstraint),
    /// A `DCM2_cte_h_constraint` (0x4a8f90) of a bond of a star d node with no bond item
    H(HConstraint),
    /// A `DCM2_cte_rigid_constraint` (0x4a9520) of `make_implied_angle`
    Rigid(RigidConstraint),
}

/// A `DCM2_cte_rigid_constraint` (0x1c8 bytes, constructor 0x4a9520, vtable 0xdcdad0) of `make_implied_angle`
/// (0x4a99b0): the implied PARALLEL (the type 4) of two direction type nodes.
///
/// The compute node (+408) and the support node (+416), the type (+424) and the value (+432) are as in
/// [`EquivalenceConstraint`]. The constructor writes the count +444: the argument, or for an argument of 0 or less
/// `(type == 2) + 1`. The byte +440 is `true` for the types 0 and 6, and `calculate_and_set_root` (0x49a780) acts
/// only for the type 0. The vtable (read from the relocations of the library): `type` (0x499020), `value`
/// (0x499030), `equivalence` (0x499130: no d node gives 0), the classes and the g nodes of the two nodes (0x4991c0,
/// 0x499050, 0x4991d0, 0x499060), the base support2 (null), `n_constraints` (0x499040, the count +444),
/// `between_rigid` (0x4bb600: 1), `inside_set` (0x499cd0: `my_set(false)` of the compute g node), `implies_parallel`
/// (0x49a630), `move_compute_gnode` (0x49a4a0), and `load_bond_data` (0x49a1a0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) struct RigidConstraint {
    /// The two nodes, the type, and the value
    pub(super) base: EquivalenceConstraint,
    /// The count +444
    pub(super) n_constraints: i32,
}

/// A `DCM2_cte_h_constraint` (0x1b8 bytes, constructor 0x4a8f90, vtable 0xdcd7a0) of the second part of
/// `stack_constraints_to_fixed` (0x4b60d0) and `stack_constraints_to_excited` (0x4b5330): a bond of a star d node.
///
/// The constructor keeps the bond (+408) and three type nodes (slot 333): the compute node of the g node of the bond
/// (`original_geometry_node`) for `applies_to` of the bond (+416), and for a star d node (slot 279) the nodes of the
/// other two nodes of the star for `applies_to` of the first bond of the other two star d nodes (+424 and +432). The
/// two stack functions make it only for a star d node. Its vtable (read with `gdb`) has the slots of
/// `DCM2_cte_constraint` with the d node of the bond, except slots 29, 30, and 34 thru 39 (the bond, the d node, the
/// three classes, and their g nodes), and the base slots 41 (`excited_value`, 0x498f10: `false`), 47, and 48 (no help
/// data). The analysis changes no class while it runs, thus the port keeps the g nodes and the classes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) struct HConstraint {
    /// The bond (+408)
    pub(super) bond: Id<Bond>,
    /// The class of the compute type node (+416)
    pub(super) compute_class: Id<TypeClass>,
    /// The g node of the first other node of the star (+424 → +56)
    pub(super) support_g: Id<GNode>,
    /// The class of the first other node of the star
    pub(super) support_class: Id<TypeClass>,
    /// The g node of the second other node of the star (+432 → +56)
    pub(super) support2_g: Id<GNode>,
    /// The class of the second other node of the star
    pub(super) support2_class: Id<TypeClass>,
}

/// A `DCM2_cte_equivalence_constraint` (0x1b8 bytes, constructor 0x4a9140, vtable 0xdcd938) of
/// `make_equivalence_concentric` (0x4a9430) or `make_equivalence_parallel` (0x4a9220).
///
/// The original keeps two type nodes: the compute node (+408) and the support node (+416). The constructor reads
/// the support node from the compute node: the type node of the g node of the constrained geometry (+48) of the
/// compute class, for the kind of the compute class. The analysis changes no class while it runs, thus the port
/// keeps the g nodes and the classes of the two nodes.
#[derive(Clone, Copy, Debug)]
pub(super) struct EquivalenceConstraint {
    /// The g node of the compute type node (+408 → +56)
    pub(super) compute_g: Id<GNode>,
    /// The class of the compute type node (`DCM2_type_node::type_class`)
    pub(super) compute_class: Id<TypeClass>,
    /// The g node of the support type node (+416 → +56)
    pub(super) support_g: Id<GNode>,
    /// The class of the support type node
    pub(super) support_class: Id<TypeClass>,
    /// The dimension type (+424): 2 for a concentric, 4 for a parallel
    pub(super) kind: i32,
    /// The value (+432): 0 or π
    pub(super) value: f64,
}

impl PartialEq for EquivalenceConstraint {
    fn eq(&self, other: &Self) -> bool {
        self.compute_g == other.compute_g
            && self.compute_class == other.compute_class
            && self.support_g == other.support_g
            && self.support_class == other.support_class
            && self.kind == other.kind
            && self.value.to_bits() == other.value.to_bits()
    }
}

impl Eq for EquivalenceConstraint {}

/// The four counts of `DCM2_cte_constraint::constraint_counts` (0x4a8120): the angular, the positional, and the
/// internal freedom constraints of the indices 0 and 1.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(super) struct ConstraintCounts {
    /// The angular constraints (d node slot 328, or `n_angular_constraints` 0x4a8050)
    pub(super) angular: i32,
    /// The positional constraints (d node slot 329, or `n_positional_constraints` 0x4a80b0)
    pub(super) positional: i32,
    /// The constraints of the internal freedom 0 (d node slot 330 with 0)
    pub(super) internal_0: i32,
    /// The constraints of the internal freedom 1 (d node slot 330 with 1)
    pub(super) internal_1: i32,
}

/// The roots that `DCM2_preserve_full_root_information` (0x43a750) keeps: the two circle roots (+240 and +244), the two
/// roots of the dimension data, and the bits [`KEPT_ROOT_BITS`] of its flag word.
#[derive(Clone, Copy, Debug)]
pub(super) struct KeptRoots {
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
    /// Slot 30 (`dnode`): the d node of the bond of a tch constraint (0x498f50) or of an h constraint (0x498fa0), and
    /// null for an equivalence constraint (the base 0x4bb5a0). O(1).
    pub(super) fn cte_dnode(&self, k: CteConstraint) -> Option<Id<DNode>> {
        self.cte_hnode(k).map(|h| self.bonds[h].d_node)
    }

    /// Slot 29 (`hnode`): the bond of the item of a tch constraint (+408 → +64, 0x498f40), the bond of an h
    /// constraint (+408, 0x498f90), and null for an equivalence constraint (the base 0x4bb590). O(1).
    pub(super) fn cte_hnode(&self, k: CteConstraint) -> Option<Id<Bond>> {
        match k {
            CteConstraint::Tch(item) => Some(self.type_classes.items[item].bond),
            CteConstraint::H(c) => Some(c.bond),
            CteConstraint::Equivalence(_) | CteConstraint::Rigid(_) => None,
        }
    }

    /// The d node of a constraint whose class has one (a tch or an h constraint): the reads of `unsatisfied` and of the
    /// solve leaves. O(1).
    ///
    /// # Panics
    ///
    /// For an equivalence constraint: the case of `unsatisfied(i, g)` (0x4a6400) with no d node (task K.5).
    fn cte_tch_dnode(&self, k: CteConstraint) -> Id<DNode> {
        self.cte_dnode(k).unwrap_or_else(|| {
            core_stop(
                "DCM2_cte_constraint::unsatisfied of an equivalence constraint",
                0x4a_6400,
            )
        })
    }

    /// Slot 31 (`type`): the type (+236) of the d node (0x498eb0), or the dimension type (+424) of an equivalence
    /// constraint (0x498fe0). O(1).
    pub(super) fn cte_type(&self, k: CteConstraint) -> i32 {
        match k {
            CteConstraint::Tch(_) | CteConstraint::H(_) => self.d_nodes[self.cte_tch_dnode(k)].kind.0,
            CteConstraint::Equivalence(e) | CteConstraint::Rigid(RigidConstraint { base: e, .. }) => e.kind,
        }
    }

    /// Slot 32 (`value`): `DCM2_d_node::value` (0x409e00, slot 95 `solved_value`) of the d node (0x4991e0), or the
    /// value (+432) of an equivalence constraint (0x498ff0). O(1).
    pub(super) fn cte_value(&self, k: CteConstraint) -> f64 {
        match k {
            CteConstraint::Tch(_) | CteConstraint::H(_) => self.solved_value(self.cte_tch_dnode(k)),
            CteConstraint::Equivalence(e) | CteConstraint::Rigid(RigidConstraint { base: e, .. }) => e.value,
        }
    }

    /// Slot 33 (`equivalence`): `equivalence_constraining(false)` of the d node is not 0 (0x499130), and `true` for an
    /// equivalence constraint (0x4bb5f0). O(1).
    pub(super) fn cte_equivalence(&self, k: CteConstraint) -> bool {
        match self.cte_dnode(k) {
            Some(d) => self.equivalence_constraining(d, false).is_some_and(|g| g.0 != 0),
            None => matches!(k, CteConstraint::Equivalence(_)),
        }
    }

    /// Slot 34 (`compute_class`): the class of the item (0x498f60), or of the compute type node (0x4991a0 of an
    /// equivalence constraint, 0x499170 of an h constraint). O(1).
    pub(super) fn cte_compute_class(&self, k: CteConstraint) -> Id<TypeClass> {
        match k {
            CteConstraint::Tch(item) => self.type_classes.items[item].class,
            CteConstraint::Equivalence(e) | CteConstraint::Rigid(RigidConstraint { base: e, .. }) => e.compute_class,
            CteConstraint::H(c) => c.compute_class,
        }
    }

    /// Slot 36 (`support_class`): the class of the partner item (+80, 0x498f70), or of the support type node
    /// (0x4991b0 of an equivalence constraint, 0x499180 of an h constraint). O(1).
    pub(super) fn cte_support_class(&self, k: CteConstraint) -> Id<TypeClass> {
        match k {
            CteConstraint::Tch(item) => self.excited_partner_class(item),
            CteConstraint::Equivalence(e) | CteConstraint::Rigid(RigidConstraint { base: e, .. }) => e.support_class,
            CteConstraint::H(c) => c.support_class,
        }
    }

    /// Slot 35 (`compute_gnode`): the g node of the bond of the item (0x499970), or of the compute type node
    /// (0x499000 of an equivalence constraint, 0x498fb0 of an h constraint: the g node of the bond). O(1).
    pub(super) fn cte_compute_gnode(&self, k: CteConstraint) -> Id<GNode> {
        match k {
            CteConstraint::Tch(item) => self.bonds[self.type_classes.items[item].bond].g_node,
            CteConstraint::Equivalence(e) | CteConstraint::Rigid(RigidConstraint { base: e, .. }) => e.compute_g,
            CteConstraint::H(c) => self.bonds[c.bond].g_node,
        }
    }

    /// Slot 37 (`support_gnode`): the g node of the bond of the partner item (0x4999c0), or of the support type node
    /// (0x499010). O(1).
    ///
    /// # Panics
    ///
    /// For an item with no partner.
    pub(super) fn cte_support_gnode(&self, k: CteConstraint) -> Id<GNode> {
        match k {
            CteConstraint::Tch(item) => {
                let partner = self.type_classes.items[item]
                    .partner
                    .expect("support_gnode (0x4999c0) reads the partner item (+80)");
                self.bonds[self.type_classes.items[partner].bond].g_node
            }
            CteConstraint::Equivalence(e) | CteConstraint::Rigid(RigidConstraint { base: e, .. }) => e.support_g,
            CteConstraint::H(c) => c.support_g,
        }
    }

    /// Slot 39 (`support2_gnode`, 0x499d20): for a d node with a star (slot 279), the g node of the first bond (+120)
    /// of the third star d node (+544), else `None`. The base (0x4bb5c0) of an equivalence constraint gives `None`,
    /// and an h constraint (0x498fd0) gives the g node of its third type node. O(1).
    pub(super) fn cte_support2_gnode(&self, k: CteConstraint) -> Option<Id<GNode>> {
        if let CteConstraint::H(c) = k {
            return Some(c.support2_g);
        }
        let star = self.star_of_d(self.cte_dnode(k)?)?;
        let third = self.star_d_nodes(star)[2];
        Some(self.bonds[self.d_nodes[third].bonds[0]].g_node)
    }

    /// Slot 38 (`support2_class`, 0x49ab90): for a d node with a star (slot 279), the class of the third node. A star
    /// with no rigid star (slot 131) gives `DCM2_h_node::type_class` of the first bond of the third star d node. A
    /// rigid star gives the class of the g node of that bond (slot 334) for `g_comp_third` in the modes 0 thru 5,
    /// else for the component 0. A d node with no star gives `None`, and so does the base (0x4bb5b0) of an equivalence
    /// constraint. An h constraint (0x499190) gives the class of its third type node. O(1).
    pub(super) fn cte_support2_class(&self, x: &Excited, k: CteConstraint) -> Option<Id<TypeClass>> {
        if let CteConstraint::H(c) = k {
            return Some(c.support2_class);
        }
        let star = self.star_of_d(self.cte_dnode(k)?)?;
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

    /// Slot 40 (`DCM2_cte_constraint::to_excited`, 0x499600): `true` if the support class (slot 36) is in the flagged
    /// nodes +1104 (the mask +2168), else if the support2 class (slot 38) exists and is in +1104. O(1).
    pub(super) fn cte_to_excited(&self, x: &Excited, k: CteConstraint) -> bool {
        if x.defined.contains(self.cte_support_class(k)) {
            return true;
        }
        self.cte_support2_class(x, k).is_some_and(|c| x.defined.contains(c))
    }

    /// Slot 41 (`excited_value`): `DCM2_cte_tch_constraint::excited_value` (0x49adb0) of the d node of a tch
    /// constraint, the same reads as `exciting_value` ([`Self::excited_exciting_value`]), and `false` for the base
    /// (0x498f10) of an equivalence constraint and of an h constraint. O(1).
    pub(super) fn cte_excited_value(&self, x: &Excited, k: CteConstraint) -> bool {
        match k {
            CteConstraint::Tch(item) => {
                let d = self.bonds[self.type_classes.items[item].bond].d_node;
                self.excited_exciting_value(x, d, x.tt)
            }
            CteConstraint::Equivalence(_) | CteConstraint::H(_) | CteConstraint::Rigid(_) => false,
        }
    }

    /// Slot 42 (`n_constraints`): the rows of the d node (slot 64, 0x499910), or for an equivalence constraint
    /// (0x499aa0) 1 for the types 4 and 6, 2 for the type 2, else 0. O(1).
    pub(super) fn cte_n_constraints(&self, k: CteConstraint) -> i32 {
        match k {
            CteConstraint::Tch(_) | CteConstraint::H(_) => self.d_rows(self.cte_tch_dnode(k)),
            CteConstraint::Equivalence(e) => {
                if e.kind & !2 == 4 {
                    1
                } else {
                    2 * i32::from(e.kind == 2)
                }
            }
            CteConstraint::Rigid(r) => r.n_constraints,
        }
    }

    /// Slot 43 (`between_rigid`): slot 147 (`between_rigid(false)`) of the d node (0x498ed0), or for an equivalence
    /// constraint (0x499b20) the two g nodes unmovable (slot 94), or in one set. O(1).
    pub(super) fn cte_between_rigid(&self, k: CteConstraint) -> bool {
        match k {
            CteConstraint::Tch(_) | CteConstraint::H(_) => self.d_between_rigid(self.cte_tch_dnode(k), false),
            CteConstraint::Equivalence(e) => {
                if self.unmovable(e.compute_g) && self.unmovable(e.support_g) {
                    return true;
                }
                let set = self.my_set(e.compute_g);
                set.is_some() && set == self.my_set(e.support_g)
            }
            CteConstraint::Rigid(_) => true,
        }
    }

    /// Slot 44 (`inside_set`): `DCM2_d_node::inside_set` of the d node (0x499380), or for an equivalence constraint
    /// (0x499c00) the common set of its two g nodes. O(1).
    pub(super) fn cte_inside_set(&self, k: CteConstraint) -> Option<Id<GNode>> {
        match k {
            CteConstraint::Tch(_) | CteConstraint::H(_) => self.d_inside_set(self.cte_tch_dnode(k)),
            CteConstraint::Equivalence(e) => {
                let set = self.my_set(e.compute_g)?;
                (self.my_set(e.support_g) == Some(set)).then_some(set)
            }
            CteConstraint::Rigid(r) => self.my_set(r.base.compute_g),
        }
    }

    /// Slot 45 (`implies_parallel`): `DCM2_d_node::implies_parallel` (0x27b3a0) of the d node (0x499490), or for an
    /// equivalence constraint (0x49a040) the types 2 and 6 with a compute class of the bit 0x1. O(1).
    ///
    /// The d node: with the bit 0 of +296, the geometry of the first bond is a line or an ellipse (the type AND ~2 is
    /// 1). Else the type 0 with two lines.
    pub(super) fn cte_implies_parallel(&self, k: CteConstraint) -> bool {
        match k {
            CteConstraint::Tch(_) | CteConstraint::H(_) => {
                let d = self.cte_tch_dnode(k);
                let node = &self.d_nodes[d];
                let [h1, h2] = node.bonds;
                let kind = |h: Id<Bond>| self.geometry(self.bonds[h].g_node).kind.0;
                if node.flags & 1 != 0 {
                    return kind(h1) & !2 == 1;
                }
                node.kind.0 == 0 && kind(h1) == 1 && kind(h2) == 1
            }
            CteConstraint::Equivalence(e) => {
                e.kind & !4 == 2 && self.type_classes.classes[e.compute_class].kind().0 & 1 != 0
            }
            CteConstraint::Rigid(RigidConstraint { base: e, .. }) => {
                let kind = |c: Id<TypeClass>| self.type_classes.classes[c].kind();
                if !matches!(e.kind, 0 | 6)
                    || kind(e.compute_class) != GComp::LINE
                    || kind(e.support_class) != GComp::LINE
                {
                    return false;
                }
                core_stop(
                    "DCM2_type_class::same_direction_class of DCM2_cte_rigid_constraint::implies_parallel",
                    0x49_a630,
                )
            }
        }
    }

    /// `DCM2_cte_constraint::an_angle()` (0x4a5930): slot 105 (`an_angle`) of the d node, or `effective_type` 1 of
    /// the type of an equivalence constraint. O(1).
    pub(super) fn cte_an_angle(&self, k: CteConstraint) -> bool {
        match self.cte_dnode(k) {
            Some(d) => self.d_an_angle(d),
            None => crate::measure::residual::effective_type(ConstraintKind(self.cte_type(k))).0 == 1,
        }
    }

    /// `DCM2_cte_constraint::constraint_counts(&a, &p, &i0, &i1)` (0x4a8120). O(1).
    ///
    /// With a d node: slots 328 thru 330 of the d node. The base `n_angular_constraints` (0x3fe360) is slot 204
    /// (`angle(false)`), `n_positional_constraints` (0x401810) the rows less the angular count, and
    /// `n_internal_freedom_constraints(i)` (0x4011e0): the type 44 and 12 give `i == 0`, the type 45 `i == 1`, and the
    /// type 6 with the bit 0 of +296 reads the geometry type of the first bond: 2 and 12 give `i == 0`, 3 gives 1.
    /// Each other d node gives 0. With no d node: `n_angular_constraints` (0x4a8050) is `n_constraints` for the types
    /// 1, 4, and 5, `n_positional_constraints` (0x4a80b0) is `n_constraints` for the types 0, 2, and 6 (the bits of
    /// 69), and the internal counts are 0.
    ///
    /// # Panics
    ///
    /// For a star d node (slot 279): the overrides of the rigid star d nodes (`DCM2_rigid_star_d_node`, 0x9cb…) and
    /// the midstar d node, and the change of the component of a rigid star (task K.5).
    pub(super) fn cte_constraint_counts(&self, k: CteConstraint) -> ConstraintCounts {
        let Some(d) = self.cte_dnode(k) else {
            let kind = self.cte_type(k);
            let n = self.cte_n_constraints(k);
            return ConstraintCounts {
                angular: if kind == 1 || (4..=5).contains(&kind) { n } else { 0 },
                positional: if matches!(kind, 0 | 2 | 6) { n } else { 0 },
                internal_0: 0,
                internal_1: 0,
            };
        };
        if self.star_of_d(d).is_some() {
            core_stop(
                "the constraint counts of a star d node in DCM2_cte_constraint::constraint_counts",
                0x4a_8120,
            );
        }
        let angular = i32::from(self.slot_204_angle(d));
        let internal = |i: i32| -> i32 {
            let node = &self.d_nodes[d];
            match node.kind.0 {
                44 | 12 => i32::from(i == 0),
                45 => i32::from(i == 1),
                6 if node.flags & 1 != 0 => match self.geometry(self.bonds[node.bonds[0]].g_node).kind.0 {
                    2 | 12 => i32::from(i == 0),
                    3 => 1,
                    _ => 0,
                },
                _ => 0,
            }
        };
        ConstraintCounts {
            angular,
            positional: self.d_rows(d) - angular,
            internal_0: internal(0),
            internal_1: internal(1),
        }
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
        let d = self.cte_tch_dnode(k);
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
        let d = self.cte_tch_dnode(k);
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

    /// `DCM2_cte_constraint::unsatisfied(N, copy, i)` (0x4a7150) of the constraint `k` with the solved copy `copy` of
    /// the node N of a compute: 0 for a satisfied constraint, 1 for a violated one, and 2 if the analysis cannot tell.
    /// O(1) plus the measure.
    ///
    /// The steps of [`Self::cte_unsatisfied_copy`], with these differences: the compute g node g1 (slot 35) moves
    /// onto `copy` (not onto a copy of its class), with the root r1 of g1 to N (0 if one is not directed, else 1 for
    /// ALIGN, 2 for ANTI_ALIGN, and −1 for the other alignments). Only g1 = g2 gives 2 at the start. The roots of g2
    /// and g3 and the moves of g2 and g3 are as in [`Self::cte_unsatisfied_copy`]. The move of g1 is
    /// `DCM2_g_node::transform_to_coincide(geometry, c, r1)` (0x591c10): `false` for a component with the bit 0 and the
    /// root 0, else `DCM2_geometry::make_equivalent(geometry, c, r1)` (0x5c7fe0, [`Self::make_equivalent_to_copy`]).
    /// At the end, slot 48 (`restore_help_data(0)`) has no effect with no help point.
    ///
    /// # Panics
    ///
    /// For a constraint with no d node (the measures of the equivalence constraints), for a support class in the state
    /// 1 or 2, and for the panics of the callees (task K.5).
    pub(super) fn cte_unsatisfied_compute(
        &mut self,
        x: &Excited,
        k: CteConstraint,
        node: Id<GNode>,
        copy: &BondGeometry<'static>,
        i: usize,
    ) -> i32 {
        let Some(d) = self.cte_dnode(k) else {
            core_stop(
                "the measures of unsatisfied (0x4a7150) of a constraint with no d node",
                0x4a_7150,
            );
        };
        if self.d_directed(d) || UNMEASURED_TYPES.contains(&self.d_nodes[d].kind.0) {
            return 2;
        }
        let support = self.cte_support_class(k);
        let support2 = self.cte_support2_class(x, k);
        if let Some(c) = [Some(support), support2].into_iter().flatten().find(|&c| {
            matches!(
                self.type_classes.classes[c].state,
                FcState::Defined | FcState::PartiallyDefined
            )
        }) {
            core_stop(
                &format!(
                    "the copy {i} of a class in the state {:?} in unsatisfied (0x4a7150)",
                    self.type_classes.classes[c].state
                ),
                0x4a_7150,
            );
        }
        let view = |s: &Self, c: Id<TypeClass>| {
            s.class_copy(c)
                .unwrap_or_else(|reason| panic!("the copy {i} of unsatisfied (0x4a7150): {reason} (task K.5)"))
        };
        let v2 = view(self, support);
        let v3 = support2.map(|c| view(self, c));
        let (g1, g2, g3) = (
            self.cte_compute_gnode(k),
            self.cte_support_gnode(k),
            self.cte_support2_gnode(k),
        );
        if g1 == g2 {
            return 2;
        }
        let roots = self.keep_roots(d);
        let saved = self
            .save_transforms(g1, g2)
            .unwrap_or_else(|reason| panic!("unsatisfied (0x4a7150): {reason} (task K.5)"));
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
        let result = self.cte_measure_compute(x, k, i, (node, copy), (g2, support, v2), third);
        if let Some(kept) = kept3 {
            let geometry = self.geometry_mut(kept.g);
            geometry.slots = kept.slots;
            geometry.inversion_376 = kept.inversion;
        }
        self.restore_transforms(&saved);
        self.restore_roots(&roots);
        result
    }

    /// The moves and the measure of [`Self::cte_unsatisfied_compute`] with the kept transforms. The caller restores
    /// the transforms and the roots. O(1) plus the measure.
    fn cte_measure_compute(
        &mut self,
        x: &Excited,
        k: CteConstraint,
        i: usize,
        (node, copy): (Id<GNode>, &BondGeometry<'static>),
        (g2, support, v2): MovedEnd,
        third: Option<MovedEnd>,
    ) -> i32 {
        let d = self.cte_tch_dnode(k);
        let g1 = self.cte_compute_gnode(k);
        let compute = self.cte_compute_class(k);
        let r1 = if self.directed(g1) && self.directed(node) {
            let class = &self.type_classes.classes[compute];
            let alignment = self
                .relative_alignment(class.partition, class.tt, g1, node)
                .unwrap_or_else(|reason| panic!("{reason} in unsatisfied (0x4a7150)"));
            match alignment {
                ALIGN => 1,
                ANTI_ALIGN => 2,
                _ => -1,
            }
        } else {
            0
        };
        let Some(r2) = self.cte_root(g2, support) else {
            return 2;
        };
        if r1 == -1 {
            return 2;
        }
        let compute_kind = self.type_classes.classes[compute].kind();
        let support_kind = self.type_classes.classes[support].kind();
        let moved_to_copy =
            !(compute_kind.0 & 1 != 0 && r1 == 0) && self.make_equivalent_to_copy(g1, copy, compute_kind, r1);
        if !moved_to_copy {
            return 2;
        }
        let moved = |s: &mut Self, n: Id<GNode>, v: &GeoView, kind: GComp, root: i32| {
            s.node_transform_to_coincide(n, v, kind, root)
                .unwrap_or_else(|reason| panic!("transform_to_coincide in unsatisfied (0x4a7150): {reason} (task K.5)"))
        };
        if !moved(self, g2, &v2, support_kind, r2) {
            return 2;
        }
        if v2.inverted() {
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
        let result = self.cte_satisfied_with_value(k, i, compute_kind, option);
        if let Some(roots) = prepared {
            self.restore_roots(&roots);
        }
        result
    }

    /// `DCM2_geometry::make_equivalent(copy, c, root)` (0x5c7fe0) of the geometry of `g` with a solved copy, for the
    /// component `comp`. O(1).
    ///
    /// - 512: `DCM2_gm_make_concentric` (0x5c6d10), the translation `value(copy) − value(g)` (`DCM2_t_make_concentric`,
    ///   0xb1f370, the position of `g` first) into the slot of the apply state of `g`, and the result `true`.
    /// - 1: `DCM2_gm_make_parallel(g, copy, root)` (0x5c6800): the rotation of `DCM2_t_make_parallel` with the root
    ///   goes into `g` (slot 38), and the result `true`.
    /// - 1025 (`LABEL_36` of the switch): if the type of `g` is the type of the copy or the line (`geometry_type` of
    ///   1025), `DCM2_gm_make_identical(g, copy, root, false)` (0x5c75b0) and `true`, else `false`.
    /// - 514: a geometry with no type bit of 0x404 gives `false`. Else `DCM2_gm_make_identical(g, copy, root, false)`
    ///   of a circle: the translation `value(copy) − value(g)` (`then_translate`), then `then_offset_1` of the radius
    ///   of the copy less the radius of `g` (slot 54). A geometry whose inversion is not the inversion of the copy
    ///   gets `toggle_inversion_flag`. The result is `true`.
    ///
    /// # Panics
    ///
    /// For the other components (the radii makers and the other identicals, task K.5), and for the identical of a
    /// geometry that is not a line.
    fn make_equivalent_to_copy(&mut self, g: Id<GNode>, copy: &BondGeometry<'static>, comp: GComp, root: i32) -> bool {
        match comp {
            GComp::POSITION => {
                let view = self.bond_globals().view;
                let p = self.bond_geometry(g).value(&view);
                let q = copy.value(&view);
                let mut t = Transform2d::IDENTITY;
                t.then_translate(q - p);
                self.gm_transform(g, &t);
                true
            }
            GComp::DIRECTION => {
                let mut t = Transform2d::IDENTITY;
                self.t_make_parallel_to(g, copy, ParallelMode::Root(root), &mut t);
                self.gm_transform(g, &t);
                true
            }
            GComp::CIRCLE => {
                if self.geometry(g).type_bit & 0x404 == 0 {
                    return false;
                }
                let view = self.bond_globals().view;
                let p = self.bond_geometry(g).value(&view);
                let q = copy.value(&view);
                let mut t = Transform2d::IDENTITY;
                t.then_translate(q - p);
                self.gm_transform(g, &t);
                let delta = copy.radius(&view) - self.bond_geometry(g).radius(&view);
                self.then_offset_1(g, delta);
                // The solved copies are not inverted: `compute(i)` stops at an inverted copy.
                if self.geometry(g).inverted() {
                    self.geometry_mut(g).toggle_inversion_flag();
                }
                true
            }
            GComp::LINE => {
                let kind = self.geometry(g).kind;
                if kind != copy.kind && kind != GeometryKind::LINE {
                    return false;
                }
                if kind != GeometryKind::LINE {
                    core_stop(
                        &format!("DCM2_gm_make_identical of the type {} with a solved copy", kind.0),
                        0x5c_75b0,
                    );
                }
                self.gm_make_identical_aligned_to(g, copy, root);
                true
            }
            _ => core_stop(
                &format!(
                    "DCM2_geometry::make_equivalent of the component {} with a solved copy",
                    comp.0
                ),
                0x5c_7fe0,
            ),
        }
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
        let d = self.cte_tch_dnode(k);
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
        let d = self.cte_tch_dnode(k);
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
    pub(super) fn cte_prepare_root(&mut self, x: &Excited, d: Id<DNode>) -> Option<KeptRoots> {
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
    pub(super) fn restore_roots(&mut self, kept: &KeptRoots) {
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
