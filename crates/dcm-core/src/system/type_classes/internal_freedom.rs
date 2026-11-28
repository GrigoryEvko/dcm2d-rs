//! The internal freedoms of the type classes (`DCM2_internal_freedom`, `DCM2_equal_intf_node`, task B.5, part t).
//!
//! An internal freedom is a group of geometries that share one internal value, for example the radius of the
//! circles of an equal radius. The make of the type classes gives each constrainable internal freedom of a geometry
//! (the radius of a circle, the value of a pattern) an equal intf node in an internal freedom of its own. An equal
//! radius then includes one internal freedom in the other. The internal freedom keeps a constrained value (+72) with a
//! state: a dimension of the radius makes it partially defined, and a fixed geometry gives it a value.
//!
//! # The data
//!
//! The internal freedom table (partition +248) has one list for each of the tt 0 and 1. An internal freedom goes to
//! the tail of its list (`DCM2_node::move_to_tail` in its constructor 0x660a00) and takes the next number of the list
//! (the dword +20). An equal intf node goes to the head of the list of its internal freedom (+200, the `DCM2_node`
//! constructor 0x730330), and the g type class data of its geometry keeps it for its index and tt (slot 17,
//! `set_equal_intf_node` 0x614830). The port keeps the internal freedom of each record entry
//! ([`super::TypeClasses::intf_nodes`]).
//!
//! # The cases that the port does not have
//!
//! The port has the constrained value of an internal freedom as its state only. A case that needs the value (a
//! geometry that does not move, a rigid r node, the merge of two values) gives the name of the case as an error, and
//! the caller marks the types tables. Then the readers of the classes stop at it. Measured with `gdb` in the six
//! COMSOL scenarios with circles and in `c8_fillet`: no scenario reaches these cases, and each internal freedom has
//! the state 0 or 1.

use dcm_frustum::app::Application;

use super::{FcState, GComp, TypeClass};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::numeric::cache::a_dimension;
use crate::system::nodes::{FixedState, GNode, RNode};
use crate::system::{Partition, System};

/// The dimension type RADIUS: the constrainable internal freedom of a circle
pub(crate) const RADIUS: i32 = 3;
/// The dimension type MAJOR_RADIUS: the first constrainable internal freedom of an ellipse
const MAJOR_RADIUS: i32 = 10;
/// The dimension type MINOR_RADIUS: the second constrainable internal freedom of an ellipse
const MINOR_RADIUS: i32 = 11;
/// Bit 27 of the g node flag word +488 (bit 3 of the byte +491), which `unmovable_without_dragged` (0x5e66e0) reads
const UNMOVABLE_BIT_491: u32 = 0x0800_0000;
/// `CSWTCH.638` (0xb87e40, read with `gdb` on the file): the count of the constrainable internal freedoms of each
/// geometry type 2 thru 25 (`DCM2_g_node::n_constrainable_internal_freedoms`, 0x27eb50)
const CONSTRAINABLE_COUNTS: [usize; 24] = [1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 2];

/// A `DCM2_internal_freedom` (0xd8 bytes, constructor 0x660a00, vtable 0xde6d60).
#[derive(Clone, Debug)]
pub struct InternalFreedom {
    /// The partition of the internal freedom table
    pub partition: Id<Partition>,
    /// The tt of the list (the list +16)
    pub tt: u8,
    /// The number (+212): the dword +20 of the list after its increase
    pub number: i32,
    /// The scalar type (+208): 1 for a circular pattern, else 0
    pub scalar: i32,
    /// The state of the constrained value (+72 → +32, thus +104)
    pub state: FcState,
    /// The equal intf nodes (the list +200, `equal_intf_node_list`), from the head
    pub members: Vec<EqualIntfNode>,
}

/// A `DCM2_equal_intf_node` (0x48 bytes, constructor 0x661210, vtable 0xde6e40): one internal freedom of one
/// geometry in an [`InternalFreedom`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct EqualIntfNode {
    /// The geometry (+56)
    pub g: Id<GNode>,
    /// The index of the internal freedom in the geometry (+64, [`intf_index`])
    pub index: usize,
    /// The dimension type (+68)
    pub dim: i32,
}

/// A `DCM2_internal_freedom_list` of one tt of the internal freedom table (partition +248, the lists +8 and +16).
#[derive(Clone, Debug, Default)]
pub struct FreedomList {
    /// The internal freedoms, from the head
    pub freedoms: Vec<Id<InternalFreedom>>,
    /// The dword +20: the last number. The clean-up writes 0.
    pub last_number: i32,
}

/// `DCM2_g_node::n_constrainable_internal_freedoms()` (0x27eb50): `CSWTCH.638` of the geometry type, or 0 for a type
/// that is not 2 thru 25. O(1).
#[must_use]
pub fn n_constrainable_internal_freedoms(kind: GeometryKind) -> usize {
    usize::try_from(kind.0 - 2)
        .ok()
        .and_then(|i| CONSTRAINABLE_COUNTS.get(i))
        .copied()
        .unwrap_or(0)
}

/// `DCM2_g_node::constrainable_internal_freedom_type(i)` (0x27eb80): the dimension type of the internal freedom `i`
/// of the geometry type `kind`. An ellipse gives 10 and 11, a pattern 27, a type 25 gives 28 and 29, the type 6
/// gives 35, and the other types give 3 (RADIUS). O(1).
#[must_use]
pub const fn constrainable_internal_freedom_type(kind: GeometryKind, i: usize) -> i32 {
    let second = if i == 0 { 0 } else { 1 };
    match kind.0 {
        3 => 10 + second,
        6 => 35,
        16 | 17 => 27,
        25 => 28 + second,
        _ => RADIUS,
    }
}

/// `DCM2_g_node::intf_index(d)` (0x27e5d0): bit `d` of 0x200020000800 for a dimension type of 45
/// (`EQUAL_MINOR_RADIUS`) or less, else 0. The types 11, 29, and 45 give 1. O(1).
#[must_use]
pub const fn intf_index(dim: i32) -> usize {
    if dim < 0 || dim > 45 {
        return 0;
    }
    ((0x2000_2000_0800_u64 >> dim) & 1) as usize
}

/// `DCM2_g_component::d_type(geometry)` (0x562960): the dimension type of the component `comp` of a geometry of the
/// type `kind`. The radius (2) gives 10 for an ellipse and 3 for the other types, 4 gives 11, 8 gives 27 (28 for the
/// type 25), 16 gives 29, 256 gives 35, 196640 and 196672 give 61, and the other components give 0. O(1).
#[must_use]
pub const fn d_type(comp: GComp, kind: GeometryKind) -> i32 {
    match comp.0 {
        2 if kind.0 == 3 => 10,
        2 => RADIUS,
        4 => 11,
        8 if kind.0 == 25 => 28,
        8 => 27,
        16 => 29,
        256 => 35,
        196_640 | 196_672 => 61,
        _ => 0,
    }
}

/// `DCM2_constrained_value::merge(a1)` (0x304250) of two states, for the values that the port has: the result
/// state. O(1).
///
/// The states 2 and 3 with a different state of `a1`, and the state 4, give `DCM2_merge_fcs`. The states 0, 1, and 5
/// give `DCM2_merge_fcs`, and a result of 2 thru 4 copies the values of `a1` (slot 2).
///
/// # Errors
///
/// For the states (2, 2) and (3, 3), which compare the two values, and for a copy of the values: the port does not
/// keep the value of an internal freedom.
pub fn merge_constrained_values(this: FcState, a1: FcState) -> Result<FcState, String> {
    use FcState::{Defined, Fixed, Frozen};
    match (this, a1) {
        (Defined, Defined) | (Fixed, Fixed) => Err(
            "the compare of two values of DCM2_constrained_value::merge (0x304250) of an internal freedom (task B.5, \
             part t)"
                .to_owned(),
        ),
        (Defined | Fixed | Frozen, _) => Ok(this.merge(a1)),
        _ => {
            let merged = this.merge(a1);
            if matches!(merged, Defined | Fixed | Frozen) {
                return Err(
                    "the copy of the value (slot 2) of DCM2_constrained_value::merge (0x304250) of an internal freedom \
                     (task B.5, part t)"
                        .to_owned(),
                );
            }
            Ok(merged)
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::verify_equal_intf_node(d, tt)` (0x6613e0): the internal freedom of the equal intf node of `g` for
    /// the dimension type `dim` in `tt`. O(r) for r radius bonds of `g`.
    ///
    /// If `g` has an equal intf node for the index of `dim` ([`intf_index`]) and `tt` (the record of the g type class
    /// data, slot 15), `DCM2_internal_freedom::add(g, dim)` ([`Self::add_to_internal_freedom`]) adds `g` to its
    /// internal freedom again. Else a new internal freedom (scalar type 1 for a circular pattern) goes to the tail of
    /// the list of `tt`, and a new equal intf node of `g` goes to the head of its members. The constructor of the
    /// node calls `add`, then it writes the node into the record (slot 17).
    ///
    /// # Errors
    ///
    /// For the tt 2: the table has the lists of the tt 0 and 1 only. And the errors of `add`: the new internal
    /// freedom then stays in its list.
    pub fn verify_equal_intf_node(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        dim: i32,
        tt: u8,
    ) -> Result<Id<InternalFreedom>, String> {
        let index = intf_index(dim);
        if tt > 1 {
            return Err(format!(
                "verify_equal_intf_node (0x6613e0) of the tt {tt}: the internal freedom table has the lists of the tt \
                 0 and 1 (task B.5, part t)"
            ));
        }
        if let Some(&f) = self.type_classes.intf_nodes.get(&(g, tt, index)) {
            self.add_to_internal_freedom(f, g, dim)?;
            return Ok(f);
        }
        let scalar = i32::from(self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN);
        let list = self.type_classes.freedom_lists.entry((p, tt)).or_default();
        list.last_number += 1;
        let number = list.last_number;
        let f = self.type_classes.freedoms.insert(InternalFreedom {
            partition: p,
            tt,
            number,
            scalar,
            state: FcState::Free,
            members: vec![EqualIntfNode { g, index, dim }],
        });
        self.type_classes
            .freedom_lists
            .entry((p, tt))
            .or_default()
            .freedoms
            .push(f);
        let added = self.add_to_internal_freedom(f, g, dim);
        self.type_classes.intf_nodes.insert((g, tt, index), f);
        added.map(|()| f)
    }

    /// `DCM2_internal_freedom::add(g, d)` (0x6610a0) of a geometry of a partition list. O(r) for r radius bonds.
    ///
    /// A geometry in a set (`my_set(g, true)`) or a geometry that does not move (slot 95,
    /// [`Self::unmovable_without_dragged`]) measures its internal freedom (`measured_internal_freedom`) and merges a
    /// constrained value with that value. For the other geometries, each of the first (active count, read again after
    /// each bond) radius bonds of +176 from the head with an r node of the type `dim` gets
    /// [`Self::add_r_node_to_internal_freedom`].
    ///
    /// # Errors
    ///
    /// For a geometry in a set or a geometry that does not move: the port does not keep the value. And the errors of
    /// [`Self::add_r_node_to_internal_freedom`].
    pub fn add_to_internal_freedom(&mut self, f: Id<InternalFreedom>, g: Id<GNode>, dim: i32) -> Result<(), String> {
        if self.measured(g) {
            return Err(
                "the measured value (DCM2_geometry::measured_internal_freedom, 0x5b0470) of a geometry that does not \
                 move in DCM2_internal_freedom::add (0x6610a0, task B.5, part t)"
                    .to_owned(),
            );
        }
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return Ok(());
        };
        let mut h = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let Some(cur) = h else { break };
            let r = self.radius_bonds[cur].r_node;
            if self.r_nodes[r].kind.0 == dim {
                self.add_r_node_to_internal_freedom(f, r)?;
            }
            h = self.radius_bonds[cur].links.next();
            i += 1;
        }
        Ok(())
    }

    /// `true` if `DCM2_internal_freedom::add(g, d)` (0x6610a0) measures the internal freedom of `g`: a geometry in a
    /// set (`my_set(g, true)`), or a geometry that does not move ([`Self::unmovable_without_dragged`]). O(1).
    #[must_use]
    pub fn measured(&self, g: Id<GNode>) -> bool {
        self.my_set(g).is_some() || self.unmovable_without_dragged(g)
    }

    /// `true` if the types tables of `p` and `tt` have the mark of the measured value of a geometry that does not move
    /// (`make::MEASURED_VALUE_MARK`). O(m) for m marks.
    fn has_measured_value_mark(&self, p: Id<Partition>, tt: u8) -> bool {
        self.type_classes
            .marks(p, tt)
            .iter()
            .any(|m| m.starts_with(super::make::MEASURED_VALUE_MARK))
    }

    /// `DCM2_internal_freedom::add(r)` (0x660bd0) of an r node of the port. O(1).
    ///
    /// Slot 82 of a plain or a lock r node (`renormalised`, 0x45bdd0) gives `false`, and an r node of the port has
    /// no variable (+128). A rigid r node (+232 bit 0) merges a constrained value with its value (slot 95). Else slot
    /// 145 (`DCM2_r_node::non_rigid_value`, measured) is `true` for a dimension (`a_dimension`), because slot 76
    /// (`hes_node`) is the base function. Then, because the object at the partition +3280 is null,
    /// `DCM2_constrained_freedom::partially_define` (0x3021d0) merges the state with 1. Measured with `gdb`: each
    /// call in the six COMSOL scenarios with circles and in `c8_fillet` is a RADIUS (or a pattern value) with no rigid
    /// bit, and it gives the state 1.
    ///
    /// # Errors
    ///
    /// For a rigid r node: the port does not keep the value. And for a change to the state 5
    /// ([`Self::check_now_contradicted`]).
    pub fn add_r_node_to_internal_freedom(&mut self, f: Id<InternalFreedom>, r: Id<RNode>) -> Result<(), String> {
        let before = self.type_classes.freedoms[f].state;
        let node = &self.r_nodes[r];
        if node.rigid {
            return Err(
                "the value of a rigid r node (DCM2_constrained_value, 0x303b50) in DCM2_internal_freedom::add (0x660bd0, \
                 task B.5, part t)"
                    .to_owned(),
            );
        }
        if a_dimension(node.kind) {
            let state = &mut self.type_classes.freedoms[f].state;
            *state = state.merge(FcState::PartiallyDefined);
        }
        self.check_now_contradicted(f, before)
    }

    /// The end of `DCM2_internal_freedom::add` (0x660bd0) and of `include` (0x65ea10): a change of the state of `f`
    /// from `before` to 5 calls `force_contradicted` (0xb32a30) and `now_contradicted` on the type class of each
    /// member. O(1).
    ///
    /// # Errors
    ///
    /// For such a change: the port does not have `force_contradicted`.
    pub fn check_now_contradicted(&self, f: Id<InternalFreedom>, before: FcState) -> Result<(), String> {
        let state = self.type_classes.freedoms[f].state;
        if before != FcState::Contradicted && state == FcState::Contradicted {
            return Err(
                "DCM2_type_class::force_contradicted (0xb32a30) of the members of a contradicted internal freedom \
                 (task B.5, part t)"
                    .to_owned(),
            );
        }
        Ok(())
    }

    /// `DCM2_g_node::unmovable_without_dragged()` (0x5e66e0, slot 95) of a node of a partition list. O(1).
    ///
    /// A fixed node (+140 = 0) with no bit 27 of +488 (bit 3 of the byte +491) gives `true` for the drag status 0, 4,
    /// or 9 or more (0x5e679d: `ja` on the status, and on the status minus 5). Each other case goes to the slots 10 and
    /// 7 of the list of the node, which give `false` and null for a partition list: the result is `false`.
    #[must_use]
    pub fn unmovable_without_dragged(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        if node.fixed != FixedState::FIXED || node.flags & UNMOVABLE_BIT_491 != 0 {
            return false;
        }
        let status = u32::from_ne_bytes(self.drag_status(g).to_ne_bytes());
        if status > 3 {
            status.wrapping_sub(5) > 3
        } else {
            status == 0
        }
    }

    /// `DCM2_g_node::internal_freedom(d)` (0x6608c0) with the tt `tt`: the internal freedom of the equal intf node of
    /// `g` for the index of `dim`, or `None`. O(1).
    #[must_use]
    pub fn internal_freedom_of(&self, g: Id<GNode>, dim: i32, tt: u8) -> Option<Id<InternalFreedom>> {
        self.type_classes.intf_nodes.get(&(g, tt, intf_index(dim))).copied()
    }

    /// `DCM2_g_node::equal_internal_freedom(d, a2)` (0x6607f0) with the tt `tt`: `g` has an internal freedom for `dim`,
    /// and `other` has the same one. O(1).
    #[must_use]
    pub fn equal_internal_freedom(&self, g: Id<GNode>, dim: i32, other: Id<GNode>, tt: u8) -> bool {
        let Some(f) = self.internal_freedom_of(g, dim, tt) else {
            return false;
        };
        self.internal_freedom_of(other, dim, tt) == Some(f)
    }

    /// `DCM2_internal_freedom::include(a1)` (0x65ea10). O(m) for m members.
    ///
    /// For two different internal freedoms: `DCM2_constrained_value::merge` ([`merge_constrained_values`]) of the two
    /// states, and the test of a change to the state 5. Then each equal intf node of `a1` from its head goes to the
    /// head of the members of `this` (slot 20, `DCM2_node::move_to_list(list, null)`), and its record entry gives
    /// `this`. Then slot 21 erases `a1` ([`Self::erase_internal_freedom`]). Measured with `gdb` in the equal radius of
    /// `x2_comsol_circles`: the states 0 and 1 give 1.
    ///
    /// # Errors
    ///
    /// The errors of [`merge_constrained_values`] and of [`Self::check_now_contradicted`]. Then `a1` stays.
    pub fn include_internal_freedom(
        &mut self,
        this: Id<InternalFreedom>,
        a1: Id<InternalFreedom>,
    ) -> Result<(), String> {
        if this == a1 {
            return Ok(());
        }
        let before = self.type_classes.freedoms[this].state;
        let merged = merge_constrained_values(before, self.type_classes.freedoms[a1].state)?;
        self.type_classes.freedoms[this].state = merged;
        self.check_now_contradicted(this, before)?;
        let tt = self.type_classes.freedoms[a1].tt;
        let members = std::mem::take(&mut self.type_classes.freedoms[a1].members);
        for node in members {
            self.type_classes.freedoms[this].members.insert(0, node);
            self.type_classes.intf_nodes.insert((node.g, tt, node.index), this);
        }
        self.erase_internal_freedom(a1);
        Ok(())
    }

    /// `DCM2_internal_freedom::erase()` (0x660fe0, slot 21): each equal intf node leaves the record of its geometry
    /// (`DCM2_equal_intf_node::erase`, 0x660f80: slot 17 with null), then the internal freedom leaves its list. O(m + f)
    /// for m members and f internal freedoms of the list.
    pub fn erase_internal_freedom(&mut self, f: Id<InternalFreedom>) {
        let Some(freedom) = self.type_classes.freedoms.remove(f) else {
            return;
        };
        for node in freedom.members {
            let key = (node.g, freedom.tt, node.index);
            if self.type_classes.intf_nodes.get(&key) == Some(&f) {
                self.type_classes.intf_nodes.remove(&key);
            }
        }
        if let Some(list) = self
            .type_classes
            .freedom_lists
            .get_mut(&(freedom.partition, freedom.tt))
        {
            list.freedoms.retain(|&x| x != f);
        }
    }

    /// `DCM2_internal_freedom_table::clean_up()` (0x660690) of `p`, in `clean_up_nodes` (0x640850): each internal
    /// freedom of the lists of the tt 0 and 1 gets slot 21 ([`Self::erase_internal_freedom`]), and the last number of
    /// each list becomes 0. O(f·(m + f)) for f internal freedoms and m members.
    pub fn clean_up_internal_freedoms(&mut self, p: Id<Partition>) {
        for tt in 0..2 {
            let Some(list) = self.type_classes.freedom_lists.get(&(p, tt)) else {
                continue;
            };
            for f in list.freedoms.clone() {
                self.erase_internal_freedom(f);
            }
            if let Some(list) = self.type_classes.freedom_lists.get_mut(&(p, tt)) {
                list.last_number = 0;
            }
        }
    }

    /// `DCM2_internal_freedom_list::merge()` (0x660050) on the list of the active tt, in
    /// `update_type_classes_from_constraints`. O(f) for f internal freedoms.
    ///
    /// With two internal freedoms or more, the function compares each pair of internal freedoms with the state 2 or 3
    /// (and with constraints, slots 199 and 200: `DCM2_g_node::n_constraints(true)` and `n_internal_constraints`,
    /// measured). For a pair whose values can be merged it makes an equal radius between them (`make_constraint`).
    /// The states 2 and 3 do not occur in the port without a mark (refer to the module text): thus the function does
    /// no work.
    ///
    /// # Errors
    ///
    /// For a list of two internal freedoms or more with the state 2 or 3.
    ///
    /// After the mark of the measured value of a geometry that does not move (`make::MEASURED_VALUE_MARK`),
    /// the original gives the internal freedom of that geometry the state 3 and its measured value, and the port keeps
    /// the state 0. The original makes an equal radius (`make_constraint`) for two such internal freedoms whose members
    /// have constraints (the sum of slot 199 `n_constraints(true)` minus slot 200 `n_internal_constraints` is not 0)
    /// and whose values can merge (`DCM2_constrained_value::can_be_merged`, 0x303e80, the states 3 and 3: the tolerance
    /// +56, the linear resolution for the scalar type 0, is more than the absolute difference). For a circle, the
    /// measured RADIUS is the radius of the cache (slot 432, `circle_radius(true)`). For an ellipse, the measured
    /// MAJOR_RADIUS and MINOR_RADIUS are the two radii of the cache (slots 456 and 464,
    /// `DCM2_ellipse::ellipse_major_radius(true)` and `ellipse_minor_radius(true)`, as `measured_internal_freedom`
    /// 0x5b0470 calls them). As for the circle, the port does not apply the scale and the offset of the status 1.
    ///
    /// # Panics
    ///
    /// After the mark of the measured value: for two internal freedoms with values that can merge (the equal radius
    /// is not ported), and for a measured member that is not a circle or an ellipse with a cache.
    pub fn merge_internal_freedom_list(&self, p: Id<Partition>, tt: u8) -> Result<(), String> {
        let Some(list) = self.type_classes.freedom_lists.get(&(p, tt)) else {
            return Ok(());
        };
        if self.has_measured_value_mark(p, tt) {
            let mut values = Vec::new();
            for &f in &list.freedoms {
                let members = &self.type_classes.freedoms[f].members;
                let Some(measured) = members.iter().find(|m| self.measured(m.g)) else {
                    continue;
                };
                let constraints: i32 = members
                    .iter()
                    .map(|m| self.n_constraints(m.g, true) - self.n_internal_constraints(m.g))
                    .sum();
                if constraints == 0 {
                    continue;
                }
                let value = match (measured.dim, self.cached_value(measured.g)) {
                    (RADIUS, Some(GeometryValue::Circle { radius, .. })) => Some(radius),
                    (MAJOR_RADIUS, Some(GeometryValue::Ellipse { major_radius, .. })) => Some(major_radius),
                    (MINOR_RADIUS, Some(GeometryValue::Ellipse { minor_radius, .. })) => Some(minor_radius),
                    _ => None,
                };
                let Some(radius) = value else {
                    panic!(
                        "the measured value of the dimension type {} of the geometry type {} in \
                         DCM2_internal_freedom_list::merge (0x660050) comes with task B.5, part t",
                        measured.dim,
                        self.geometry(measured.g).kind.0
                    );
                };
                values.push(radius);
            }
            let linear = self.globals.resolutions.linear;
            for (i, a) in values.iter().enumerate() {
                assert!(
                    values[i + 1..].iter().all(|b| jbe(linear, (a - b).abs())),
                    "the equal radius of DCM2_internal_freedom_list::merge (0x660050) between two measured values comes \
                     with task B.5, part t"
                );
            }
        }
        let defined = list
            .freedoms
            .iter()
            .any(|&f| matches!(self.type_classes.freedoms[f].state, FcState::Defined | FcState::Fixed));
        if list.freedoms.len() > 1 && defined {
            return Err(
                "DCM2_internal_freedom_list::merge (0x660050) of an internal freedom with the state 2 or 3 (task B.5, \
                 part t)"
                    .to_owned(),
            );
        }
        Ok(())
    }

    /// `DCM2_internal_freedom_list::prune()` (0x65ffb0) on the list of the active tt, at the decompiled line 2255 of
    /// `prune_overconstrained`: `DCM2_internal_freedom::prune` (0x65ed10) of each internal freedom returns at once
    /// unless its state is 3. The state 3 does not occur in the port (refer to the module text). O(f) for f internal
    /// freedoms.
    ///
    /// After the mark of the measured value of a geometry that does not move (`make::MEASURED_VALUE_MARK`),
    /// the internal freedom of that geometry has the state 3 in the original, and the port keeps the state 0. Its
    /// prune changes the graph only with two members or more with a value (the measured value, or the value of a
    /// rigid RADIUS: `set_status(14)` or `force_contradicted`), or with a circular pattern member
    /// (`prune_circular_pattern_angles`). An internal freedom gets a second member only from an equal radius (the d
    /// node types 12, 44, and 45). Measured with `gdb`: in 15 recorded scenarios with this mark, each internal freedom
    /// with the state 3 has one member, and its prune changes nothing.
    ///
    /// # Panics
    ///
    /// For an internal freedom with the state 3: its prune comes with task B.5, part t. And after the mark of the
    /// measured value, for a partition with an equal radius or a circular pattern.
    pub fn prune_internal_freedom_list(&self, p: Id<Partition>) {
        let tt = self.active_tt(p);
        let Some(list) = self.type_classes.freedom_lists.get(&(p, tt)) else {
            return;
        };
        if self.has_measured_value_mark(p, tt) {
            let equal_radius = self.d_nodes.iter().any(|(_, d)| {
                matches!(d.kind.0, 12 | 44 | 45) && d.links.list_field().and_then(|l| self.d_owner.get(&l)) == Some(&p)
            });
            let pattern = self.g_nodes.iter().any(|(g, node)| {
                self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN
                    && node.links.list_field().and_then(|l| self.owner.get(&l)) == Some(&p)
            });
            assert!(
                !equal_radius && !pattern,
                "DCM2_internal_freedom::prune (0x65ed10) of the measured value of a geometry that does not move, with an \
                 equal radius or a circular pattern, comes with task B.5, part t"
            );
        }
        for &f in &list.freedoms {
            assert!(
                self.type_classes.freedoms[f].state != FcState::Fixed,
                "DCM2_internal_freedom::prune (0x65ed10) of a fixed internal freedom comes with task B.5, part t"
            );
        }
    }

    /// `merge_dependent_classes()` (0x280d00): [`Self::merge_point_dependent_classes`] of each class of the table 1
    /// (the positions) from the head, then [`Self::merge_internal_freedom_dependent_classes`] of each internal freedom
    /// of the list of `tt`. O(k·m² + f·m²) for k classes, f internal freedoms, and m members, plus the merges.
    pub fn merge_dependent_classes(&mut self, p: Id<Partition>, tt: u8) {
        for class in self.type_classes.classes_of_unchecked(p, tt, 1) {
            self.merge_point_dependent_classes(p, class, tt);
        }
        let freedoms = self
            .type_classes
            .freedom_lists
            .get(&(p, tt))
            .map_or_else(Vec::new, |list| list.freedoms.clone());
        for f in freedoms {
            self.merge_internal_freedom_dependent_classes(p, f, tt);
        }
    }

    /// `merge_point_dependent_classes(class)` (0x27ff60, static) of a position class. O(m²) for m members, plus the
    /// merges.
    ///
    /// The walk of the members from the head with a flag (`DCM2_auto_reset_flag`): a member A that is not flagged and
    /// is a circle (the type 2 or 12) with a circle class (514) compares itself with each member B after it, from
    /// the next member to the tail. The first B is the next member with no test of the head, thus the only member of a
    /// class compares itself with itself. If B has a circle class and the same radius internal freedom as A
    /// ([`Self::equal_internal_freedom`] with RADIUS), [`Self::merge_type_classes`] merges the circle classes of A and B,
    /// and B gets the flag. The next A is the next member, and the walk stops when the next member of A is the head:
    /// the last member is not an A, unless it is the only member (0x27ffc6 and 0x2800e4). Measured with `gdb`: each
    /// merge in the six COMSOL scenarios with circles and in `c8_fillet` is a merge of a circle with itself.
    ///
    /// An ellipse member A that is not flagged (0x280130) does the same walk with the ellipse classes (519) and the test
    /// `ellipses_merge`. Each B that passes the test gets the merge and the flag.
    pub fn merge_point_dependent_classes(&mut self, p: Id<Partition>, class: Id<TypeClass>, tt: u8) {
        let members = self.type_classes.classes[class].members.clone();
        let n = members.len();
        if n == 0 {
            return;
        }
        let mut flagged = vec![false; n];
        let mut i = 0;
        loop {
            let a = members[i];
            let kind = self.geometry(a).kind;
            let circle = kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE;
            if !flagged[i] && circle {
                let comp = GComp::of_kind(kind);
                if self.type_classes.type_class_unchecked(a, comp, tt).is_some() {
                    let mut j = (i + 1) % n;
                    loop {
                        let b = members[j];
                        if self.type_classes.type_class_unchecked(b, comp, tt).is_some()
                            && self.equal_internal_freedom(a, RADIUS, b, tt)
                        {
                            self.merge_type_classes(p, a, comp, b, tt);
                            flagged[j] = true;
                        }
                        j += 1;
                        if j >= n {
                            break;
                        }
                    }
                }
            } else if !flagged[i] && kind == GeometryKind::ELLIPSE {
                let comp = GComp::ELLIPSE;
                let mut j = (i + 1) % n;
                loop {
                    let b = members[j];
                    if self.ellipses_merge(a, b, tt) {
                        self.merge_type_classes(p, a, comp, b, tt);
                        flagged[j] = true;
                    }
                    j += 1;
                    if j >= n {
                        break;
                    }
                }
            }
            i = (i + 1) % n;
            if (i + 1) % n == 0 {
                return;
            }
        }
    }

    /// The test of the ellipse walk of `merge_point_dependent_classes` (0x280130) for a member A and a member B of
    /// one position class. O(1).
    ///
    /// B must be an ellipse, the ellipse classes (519, slot 334) of A and B must be different, A and B must have the
    /// same major radius internal freedom (10), and B must have a minor radius internal freedom (11): the original
    /// compares the internal freedom 11 of B with that of B (0x2801ad, `rdi` = `rsi` = B). A and B must be directed,
    /// and their direction classes (`DCM2_g_node::direction_class`) must be the same. If one direction class is null,
    /// A must be B.
    fn ellipses_merge(&self, a: Id<GNode>, b: Id<GNode>, tt: u8) -> bool {
        let tc = &self.type_classes;
        if self.geometry(b).kind != self.geometry(a).kind
            || tc.type_class_unchecked(a, GComp::ELLIPSE, tt) == tc.type_class_unchecked(b, GComp::ELLIPSE, tt)
            || !self.equal_internal_freedom(a, MAJOR_RADIUS, b, tt)
            || !self.equal_internal_freedom(b, MINOR_RADIUS, b, tt)
            || !self.directed(a)
            || !self.directed(b)
        {
            return false;
        }
        match (
            tc.type_class_unchecked(a, GComp::DIRECTION, tt),
            tc.type_class_unchecked(b, GComp::DIRECTION, tt),
        ) {
            (Some(x), Some(y)) => x == y,
            _ => a == b,
        }
    }

    /// `merge_internal_freedom_dependent_classes(f)` (0x27b020, static): the merge of the circle classes of the
    /// circles of one internal freedom with one position class. O(m²) for m members, plus the merges.
    ///
    /// 1. The sum s of the member counts of the position classes of the circle members (the types 2 and 12), with
    ///    `cvtsi2sd` and `addsd` (the count plus s), and the average s / n for n members.
    /// 2. The walk of the members A from the head: a circle with a position class of two members or more, and with n
    ///    not more than the average (`comisd` with `ja` at 0x27b166), compares itself with each circle member B after
    ///    it. With two position classes that are the same: two circle classes (514) that are different merge, and a
    ///    missing circle class merges if A is not B. With a missing position class nothing merges.
    /// 3. A merge is [`Self::merge_type_classes`] of A and B for 514, with `modify_type_classes`.
    ///
    /// Measured with `gdb`: the function merges nothing in the six COMSOL scenarios with circles and in `c8_fillet`.
    pub fn merge_internal_freedom_dependent_classes(&mut self, p: Id<Partition>, f: Id<InternalFreedom>, tt: u8) {
        let members: Vec<Id<GNode>> = self.type_classes.freedoms[f].members.iter().map(|m| m.g).collect();
        if members.is_empty() {
            return;
        }
        let circle = |s: &Self, g: Id<GNode>| {
            let kind = s.geometry(g).kind;
            kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE
        };
        let point_class = |s: &Self, g: Id<GNode>| s.type_classes.type_class_unchecked(g, GComp::POSITION, tt);
        let circle_class = |s: &Self, g: Id<GNode>| s.type_classes.type_class_unchecked(g, GComp::CIRCLE, tt);
        let count_of = |s: &Self, c: Id<TypeClass>| {
            i32::try_from(s.type_classes.classes[c].members.len()).expect("a count of a node list")
        };
        let mut sum = 0.0_f64;
        for &g in &members {
            if circle(self, g)
                && let Some(c) = point_class(self, g)
            {
                // The original adds the count to the sum (`addsd`). The addition of two numbers is commutative.
                sum += f64::from(count_of(self, c));
            }
        }
        let count = f64::from(i32::try_from(members.len()).expect("a count of a node list"));
        let average = sum / count;
        for (i, &a) in members.iter().enumerate() {
            if !circle(self, a) {
                continue;
            }
            let Some(position) = point_class(self, a) else {
                continue;
            };
            if count_of(self, position) <= 1 || count > average {
                continue;
            }
            for &b in &members[i + 1..] {
                if !circle(self, b) {
                    continue;
                }
                let merge = match (point_class(self, a), point_class(self, b)) {
                    (Some(x), Some(y)) if x == y => match (circle_class(self, a), circle_class(self, b)) {
                        (Some(c1), Some(c2)) => c1 != c2,
                        _ => a != b,
                    },
                    _ => false,
                };
                if merge {
                    self.merge_type_classes(p, a, GComp::CIRCLE, b, tt);
                }
            }
        }
    }

    /// The equal radius of slot 210 (`DCM2_d_node::update_type_classes`, 0x2802a0, decompiled lines 143 to 155) of
    /// the d node types 12, 44, and 45. O(m + r) for m members and r radius bonds.
    ///
    /// `DCM2_g_node::verify_equal_intf_node(d)` (0x6612e0, with the active tt) of the two ends, with the dimension
    /// types of their components ([`d_type`]), then [`Self::include_internal_freedom`] of the internal freedom of the
    /// second end into the internal freedom of the first end. With the first argument `a1` of slot 210,
    /// [`Self::merge_internal_freedom_dependent_classes`] of the result.
    ///
    /// # Errors
    ///
    /// The errors of [`Self::verify_equal_intf_node`] and of [`Self::include_internal_freedom`].
    pub fn include_equal_internal_freedoms(
        &mut self,
        p: Id<Partition>,
        ends: [(Id<GNode>, GComp); 2],
        a1: bool,
    ) -> Result<(), String> {
        let tt = self.active_tt(p);
        let [(g1, c1), (g2, c2)] = ends;
        let d1 = d_type(c1, self.geometry(g1).kind);
        let f1 = self.verify_equal_intf_node(p, g1, d1, tt)?;
        let d2 = d_type(c2, self.geometry(g2).kind);
        let f2 = self.verify_equal_intf_node(p, g2, d2, tt)?;
        self.include_internal_freedom(f1, f2)?;
        if a1 {
            self.merge_internal_freedom_dependent_classes(p, f1, tt);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{
        EqualIntfNode, FcState, GComp, constrainable_internal_freedom_type, d_type, intf_index,
        merge_constrained_values, n_constrainable_internal_freedoms,
    };
    use crate::model::kinds::GeometryKind;
    use crate::system::pre_resolve_general::prg::tests::{Model, scenario};

    #[test]
    fn the_counts_and_the_types_of_the_constrainable_internal_freedoms() {
        // `CSWTCH.638` (0xb87e40) by geometry type, with 0 outside the types 2 thru 25.
        let counts: Vec<usize> = (0..28)
            .map(|k| n_constrainable_internal_freedoms(GeometryKind(k)))
            .collect();
        let mut expected = vec![0; 28];
        for (kind, count) in [(2, 1), (3, 2), (16, 1), (17, 1), (25, 2)] {
            expected[kind] = count;
        }
        assert_eq!(counts, expected);
        assert_eq!(n_constrainable_internal_freedoms(GeometryKind(-1)), 0);
        let types: Vec<i32> = [
            (2, 0),
            (3, 0),
            (3, 1),
            (6, 0),
            (16, 0),
            (17, 0),
            (25, 0),
            (25, 1),
            (12, 0),
        ]
        .iter()
        .map(|&(k, i)| constrainable_internal_freedom_type(GeometryKind(k), i))
        .collect();
        assert_eq!(types, [3, 10, 11, 35, 27, 27, 28, 29, 3]);
        assert_eq!(
            (0..48).filter(|&d| intf_index(d) == 1).collect::<Vec<_>>(),
            [11, 29, 45]
        );
        assert_eq!(intf_index(-1), 0);
        let circle = GeometryKind::CIRCLE;
        assert_eq!(d_type(GComp(2), circle), 3);
        assert_eq!(d_type(GComp(2), GeometryKind::ELLIPSE), 10);
        assert_eq!(d_type(GComp(4), circle), 11);
        assert_eq!(d_type(GComp(8), GeometryKind(25)), 28);
        assert_eq!(d_type(GComp(8), GeometryKind(16)), 27);
        assert_eq!(d_type(GComp(16), circle), 29);
        assert_eq!(d_type(GComp(256), circle), 35);
        assert_eq!(d_type(GComp(196_672), circle), 61);
        assert_eq!(d_type(GComp::POSITION, circle), 0);
    }

    #[test]
    fn the_merge_of_two_constrained_values() {
        use FcState::{Contradicted, Defined, Fixed, Free, Frozen, PartiallyDefined};
        assert_eq!(merge_constrained_values(Free, PartiallyDefined), Ok(PartiallyDefined));
        assert_eq!(
            merge_constrained_values(PartiallyDefined, Contradicted),
            Ok(Contradicted)
        );
        assert_eq!(merge_constrained_values(Defined, Fixed), Ok(Contradicted));
        assert_eq!(merge_constrained_values(Frozen, Frozen), Ok(Contradicted));
        assert_eq!(
            merge_constrained_values(PartiallyDefined, Fixed),
            Ok(Contradicted),
            "no copy"
        );
        for (a, b) in [(Defined, Defined), (Fixed, Fixed), (Free, Defined), (Free, Fixed)] {
            assert!(merge_constrained_values(a, b).is_err(), "({a:?}, {b:?})");
        }
    }

    /// The model of `p4_relative_transform` after the pre-resolve, with the free point 7 changed to a circle
    fn with_a_circle() -> Model {
        let mut model = scenario();
        let s = &mut model.0;
        let main = s.main;
        s.initialise_nodes(main, false);
        s.pre_resolve(main);
        s.geometry_mut(model.1[6]).kind = GeometryKind::CIRCLE;
        model
    }

    #[test]
    fn the_make_gives_a_free_circle_one_internal_freedom_and_the_clean_up_erases_it() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        let freedoms = s.type_classes.internal_freedoms_of(main, 0);
        assert_eq!(freedoms.len(), 1);
        let f = freedoms[0];
        assert_eq!((f.number, f.state, f.scalar), (1, FcState::Free, 0), "no radius bond");
        assert_eq!(
            f.members,
            [EqualIntfNode {
                g: g[6],
                index: 0,
                dim: 3
            }]
        );
        let id = s.internal_freedom_of(g[6], 3, 0).expect("the record of the circle");
        assert!(s.equal_internal_freedom(g[6], 3, g[6], 0));
        assert!(
            !s.equal_internal_freedom(g[6], 3, g[0], 0),
            "a point has no internal freedom"
        );
        assert_eq!(s.internal_freedom_of(g[6], 11, 0), None, "the index 1");
        // The merge of the dependent classes merges the circle class with itself only.
        let circle = s
            .type_classes
            .type_class(g[6], GComp::CIRCLE, 0)
            .expect("the class 514");
        assert_eq!(s.type_classes.class(circle).members, [g[6]]);
        s.prune_internal_freedom_list(main);
        s.clean_up_type_classes(main);
        assert!(s.type_classes.internal_freedoms_of(main, 0).is_empty());
        assert!(!s.type_classes.freedoms.contains(id));
        assert_eq!(s.internal_freedom_of(g[6], 3, 0), None);
        assert_eq!(s.type_classes.freedom_lists[&(main, 0)].last_number, 0);
    }

    #[test]
    fn an_include_moves_the_members_and_erases_the_other_internal_freedom() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        s.geometry_mut(g[5]).kind = GeometryKind::CIRCLE;
        let f1 = s.verify_equal_intf_node(main, g[6], 3, 0).expect("a free circle");
        let f2 = s.verify_equal_intf_node(main, g[5], 3, 0).expect("a free circle");
        assert_eq!(s.type_classes.freedoms[f2].number, 2);
        s.type_classes.freedoms[f2].state = FcState::PartiallyDefined;
        assert_eq!(
            s.verify_equal_intf_node(main, g[6], 3, 0),
            Ok(f1),
            "the second call finds the node"
        );
        assert_eq!(s.include_internal_freedom(f1, f1), Ok(()));
        assert_eq!(s.include_internal_freedom(f1, f2), Ok(()));
        let f = &s.type_classes.freedoms[f1];
        assert_eq!(f.state, FcState::PartiallyDefined);
        let members: Vec<_> = f.members.iter().map(|m| m.g).collect();
        assert_eq!(members, [g[5], g[6]], "the node of the second circle goes to the head");
        assert!(!s.type_classes.freedoms.contains(f2));
        assert_eq!(s.internal_freedom_of(g[5], 3, 0), Some(f1));
        assert!(s.equal_internal_freedom(g[5], 3, g[6], 0));
        let list: Vec<_> = s
            .type_classes
            .internal_freedoms_unchecked(main, 0)
            .iter()
            .map(|f| f.number)
            .collect();
        assert_eq!(list, [1]);
        assert!(s.verify_equal_intf_node(main, g[6], 3, 2).is_err(), "the tt 2");
        s.type_classes.freedoms[f1].state = FcState::Fixed;
        assert!(s.merge_internal_freedom_list(main, 0).is_ok(), "one internal freedom");
    }

    #[test]
    fn a_fixed_circle_marks_the_tables_at_its_measured_value() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        assert!(s.unmovable_without_dragged(g[0]), "the fixed point 1");
        assert!(!s.unmovable_without_dragged(g[6]), "the free circle");
        s.geometry_mut(g[0]).kind = GeometryKind::CIRCLE;
        let error = s.verify_equal_intf_node(main, g[0], 3, 0).expect_err("a fixed circle");
        assert!(error.contains("0x6610a0"), "{error}");
        assert_eq!(
            s.internal_freedom_of(g[0], 3, 0)
                .map(|f| s.type_classes.freedoms[f].number),
            Some(1)
        );
    }

    #[test]
    #[should_panic(expected = "DCM2_internal_freedom::prune (0x65ed10) of a fixed internal freedom")]
    fn the_prune_of_a_fixed_internal_freedom_stops() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        let f = s.verify_equal_intf_node(main, g[6], 3, 0).expect("a free circle");
        s.type_classes.freedoms[f].state = FcState::Fixed;
        s.prune_internal_freedom_list(main);
    }
}
