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
//! # The constrained value
//!
//! The constrained value (+72, a [`ConstrainedValue`]) has a state and three values. A geometry that does not move
//! (or a geometry in a set) gives its internal freedom its measured value
//! ([`System::measured_internal_freedom`]) with the state 3. Measured with `gdb` in the CAD seeds 2297, 3370,
//! 21151, 23936, 25461, and 29307: the measured geometries are fixed circles and fixed ellipses, and each internal
//! freedom of such a geometry has the state 3 with the radius of the cache.
//!
//! # The cases that the port does not have
//!
//! A case that the port does not have (a rigid r node, the equal radius that the merge of the list makes, the
//! prune of two values) gives the name of the case as an error or a panic.

use dcm_frustum::app::Application;

use super::{FcState, GComp, TypeClass};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::numeric::cache::a_dimension;
use crate::system::move_evaluate::G_MOVED;
use crate::system::nodes::{FixedState, GNode, RNode};
use crate::system::{Partition, System};

/// The dimension type RADIUS: the constrainable internal freedom of a circle
pub(crate) const RADIUS: i32 = 3;
/// The dimension type MAJOR_RADIUS: the first constrainable internal freedom of an ellipse
const MAJOR_RADIUS: i32 = 10;
/// The dimension type MINOR_RADIUS: the second constrainable internal freedom of an ellipse
const MINOR_RADIUS: i32 = 11;
/// The dimension type PATTERN_VALUE (`PATT2D_EXT|0x1`): the constrainable internal freedom of a pattern
const PATTERN_VALUE: i32 = 27;
/// Bit 27 of the g node flag word +488 (bit 3 of the byte +491), which `unmovable_without_dragged` (0x5e66e0) reads
const UNMOVABLE_BIT_491: u32 = 0x0800_0000;

/// The internal status that `DCM2_r_node::prune` (0x942a40) writes
const R_PRUNED: i32 = 11;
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
    /// The constrained value (+72). Its state (+72 → +32) is the dword +104 of the internal freedom.
    pub value: ConstrainedValue,
    /// The equal intf nodes (the list +200, `equal_intf_node_list`), from the head
    pub members: Vec<EqualIntfNode>,
}

/// A `DCM2_constrained_value` (vtable 0xd8d398) with the fields that the port reads.
///
/// The bytes +96, +97, and +98 are 0 after the two constructors of the port, and the copy (slot 2) copies them,
/// thus the compares of these bytes always agree. The byte +104 (a value in a range, `DCM2_map_into_range`) is 0: the
/// constructor 0x303b50 sets it only for a g node with a t node (slot 279), and `DCM2_g_node::t_node` (0x2775d0)
/// gives null (measured with `gdb` in the CAD seed 21151: the g node of a fixed circle has the vtable of
/// `DCM2_g_node`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ConstrainedValue {
    /// The state (+32)
    pub state: FcState,
    /// The tolerance (+56): the angular resolution (manager globals +96) for the scalar type 1, else the linear
    /// resolution (+88)
    pub tolerance: f64,
    /// The scalar type (+64)
    pub scalar: i32,
    /// The three values (+72, +80, +88)
    pub values: [f64; 3],
    /// The index of the internal freedom (+100): −1 for a measured value
    pub index: i32,
}

impl ConstrainedValue {
    /// `DCM2_constrained_value(global_data, globals, scalar)` (0x303850): the state 0, the values 0, and the index
    /// −1. O(1).
    #[must_use]
    pub fn new(scalar: i32, linear: f64, angular: f64) -> Self {
        Self {
            state: FcState::Free,
            tolerance: if scalar == 1 { angular } else { linear },
            scalar,
            values: [0.0; 3],
            index: -1,
        }
    }

    /// `DCM2_constrained_value(global_data, globals, v, g, scalar, index)` (0x303b50): the state 3 (fixed), and the
    /// three values v. O(1).
    #[must_use]
    pub fn fixed(v: f64, scalar: i32, index: i32, linear: f64, angular: f64) -> Self {
        Self {
            state: FcState::Fixed,
            values: [v; 3],
            index,
            ..Self::new(scalar, linear, angular)
        }
    }

    /// `DCM2_constrained_value(global_data, globals, a, b, c, g, scalar, index)` (0x3038d0) of a g node with no t node
    /// (slot 279): the three values. The state is 3 if the tolerance T is more than |b − a| and more than |c − a|,
    /// else 2 (`comisd`, thus a NaN gives 2). O(1).
    #[must_use]
    pub fn three(values: [f64; 3], scalar: i32, index: i32, linear: f64, angular: f64) -> Self {
        let base = Self::new(scalar, linear, angular);
        let [a, b, c] = values;
        let t = base.tolerance;
        let state = if t > (b - a).abs() && t > (c - a).abs() {
            FcState::Fixed
        } else {
            FcState::Defined
        };
        Self {
            state,
            values,
            index,
            ..base
        }
    }

    /// `true` if the value `i` of `self` and of `a1` differ: the tolerance (+56) is not more than
    /// `|self − a1|` (`comisd` with `jbe`, thus a NaN differs). O(1).
    fn differs(&self, a1: &Self, i: usize) -> bool {
        jbe(self.tolerance, (self.values[i] - a1.values[i]).abs())
    }

    /// `DCM2_constrained_value::merge(a1)` (0x304250). O(1).
    ///
    /// - The states (2, 2): a difference of one of the three values gives the state 5.
    /// - The states (3, 3): a difference of the first value gives the state 5.
    /// - The states 2 and 3 with a different state of `a1`, and the state 4: `DCM2_merge_fcs`.
    /// - The states 0, 1, and 5: `DCM2_merge_fcs`, and a result of 2 thru 4 copies `a1` (slot 2,
    ///   `DCM2_constrained_value::copy`, 0x301460: the state, the tolerance, the scalar type, the values, and the
    ///   index).
    pub fn merge(&mut self, a1: &Self) {
        use FcState::{Defined, Fixed, Frozen};
        match (self.state, a1.state) {
            (Defined, Defined) => {
                if (0..3).any(|i| self.differs(a1, i)) {
                    self.state = FcState::Contradicted;
                }
            }
            (Fixed, Fixed) => {
                if self.differs(a1, 0) {
                    self.state = FcState::Contradicted;
                }
            }
            (Defined | Fixed | Frozen, b) => self.state = self.state.merge(b),
            (a, b) => {
                let merged = a.merge(b);
                self.state = merged;
                if matches!(merged, Defined | Fixed | Frozen) {
                    *self = *a1;
                }
            }
        }
    }

    /// `DCM2_constrained_value::can_be_merged(a1)` (0x303e80). O(1).
    ///
    /// The scalar types (+64) must be equal. The states (2, 2) compare the three values, the states (3, 3) the first
    /// value. Each other pair gives `true` if `DCM2_merge_fcs` does not give 5.
    #[must_use]
    pub fn can_be_merged(&self, a1: &Self) -> bool {
        if self.scalar != a1.scalar {
            return false;
        }
        match (self.state, a1.state) {
            (FcState::Defined, FcState::Defined) => !(0..3).any(|i| self.differs(a1, i)),
            (FcState::Fixed, FcState::Fixed) => !self.differs(a1, 0),
            (a, b) => a.merge(b) != FcState::Contradicted,
        }
    }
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
        let resolutions = &self.globals.resolutions;
        let value = ConstrainedValue::new(scalar, resolutions.linear, resolutions.angular);
        let list = self.type_classes.freedom_lists.entry((p, tt)).or_default();
        list.last_number += 1;
        let number = list.last_number;
        let f = self.type_classes.freedoms.insert(InternalFreedom {
            partition: p,
            tt,
            number,
            scalar,
            value,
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
    /// [`Self::unmovable_without_dragged`]) measures its internal freedom ([`Self::measured_internal_freedom`]). A
    /// fixed constrained value with that value (0x303b50, the scalar type +208 and the index −1,
    /// [`ConstrainedValue::fixed`]) then merges into the constrained value of `f` ([`ConstrainedValue::merge`]). This
    /// path has no test of a change to the state 5. For the other geometries, each of the first (active count, read
    /// again after each bond) radius bonds of +176 from the head with an r node of the type `dim` gets
    /// [`Self::add_r_node_to_internal_freedom`].
    ///
    /// # Errors
    ///
    /// The errors of [`Self::measured_internal_freedom`] and of [`Self::add_r_node_to_internal_freedom`].
    pub fn add_to_internal_freedom(&mut self, f: Id<InternalFreedom>, g: Id<GNode>, dim: i32) -> Result<(), String> {
        if self.measured(g) {
            let v = self.measured_internal_freedom(g, dim)?;
            let resolutions = &self.globals.resolutions;
            let scalar = self.type_classes.freedoms[f].scalar;
            let measured = ConstrainedValue::fixed(v, scalar, -1, resolutions.linear, resolutions.angular);
            self.type_classes.freedoms[f].value.merge(&measured);
            return Ok(());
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
    /// rigid set (`my_set(g, true)`, [`Self::my_rigid_set`]), or a geometry that does not move
    /// ([`Self::unmovable_without_dragged`]). A member of a scalable set is not measured. O(1).
    ///
    /// Measured with `gdb` in the `feat` model of the seed 2491 (size 12, step 120): two circles of two scalable sets
    /// with an EQUAL_RADIUS keep an internal freedom in the state 0 or 1, thus `DCM2_internal_freedom::prune`
    /// (0x65ed10) does not prune the EQUAL_RADIUS, and the two sets are not resolvable at level 1.
    #[must_use]
    pub fn measured(&self, g: Id<GNode>) -> bool {
        self.my_rigid_set(g).is_some() || self.unmovable_without_dragged(g)
    }

    /// The measured value of the internal freedom `dim` of `g`, in `DCM2_internal_freedom::add(g, d)` (0x6610a0).
    /// O(1).
    ///
    /// 1. A copy of the geometry (`DCM2_copy_geometry`, 0x5bc4e0) keeps the slots of the geometry.
    /// 2. `reset_transform_to_start` (0x5b5500): the slot S(state) of the copy becomes the identity.
    /// 3. With a move transform of the system (`get_move_transform`, 0x6ff0e0: the last command 4 or 7 of the
    ///    partition, bit 5 of +488, and the node in the model changes), `apply_transform(T, false)` (0x5da760) of the
    ///    copy.
    /// 4. `DCM2_geometry::measured_internal_freedom(d)` (0x5b0470) of the copy: for a circle (the types 2 and 12) and
    ///    RADIUS, `circle_radius(true)` (slot 54, 0x5b8a20). For an ellipse, MAJOR_RADIUS gives
    ///    `ellipse_major_radius(true)` (slot 57, 0x43f9d0) and MINOR_RADIUS gives `ellipse_minor_radius(true)` (slot
    ///    58, 0x43fa40). For a pattern (the types 16 and 17) and PATTERN_VALUE, `pattern_value(true)` (slot 86,
    ///    0x5b8a80). Each reads the value of the original with no transform. In an apply state other than 0, offset 1
    ///    (offset 2 for the minor radius) of the transform of the copy goes into the value if it is not 0.0
    ///    (`apply_tr_offset_1_to`, 0x5b86d0, and `apply_tr_offset_2_to`, 0x5b9560).
    ///
    /// # Errors
    ///
    /// For a part child with no cache (the copy reads the geometry through the frustum), for the types 18 thru 21
    /// (slot 129) and 25 (slot 87), for a pair of a type and a dimension type that gives no value, and for a
    /// geometry with no cached value.
    pub fn measured_internal_freedom(&self, g: Id<GNode>, dim: i32) -> Result<f64, String> {
        self.internal_freedom_value(g, dim, true)
    }

    /// Geometry slot 49 (`DCM2_geometry::measured_internal_freedom(d)`, 0x5b0470) of the geometry of `g` itself, with
    /// its present transform, as `DCM2_internal_freedom::prune` (0x65ed10) calls it. O(1).
    ///
    /// # Errors
    ///
    /// As [`Self::measured_internal_freedom`]: a part child with no cache reads through the frustum.
    pub fn present_internal_freedom(&self, g: Id<GNode>, dim: i32) -> Result<f64, String> {
        self.internal_freedom_value(g, dim, false)
    }

    /// The value of [`Self::measured_internal_freedom`] (for a copy, `copy`) or of
    /// [`Self::present_internal_freedom`]. O(n) in the nodes of the model changes.
    fn internal_freedom_value(&self, g: Id<GNode>, dim: i32, copy: bool) -> Result<f64, String> {
        let geometry = self.geometry(g);
        let kind = geometry.kind;
        let stop = |what: &str| -> Result<f64, String> {
            Err(format!(
                "{what} in DCM2_geometry::measured_internal_freedom (0x5b0470) of the geometry type {} and the \
                 dimension type {dim} (task B.5, part t)",
                kind.0
            ))
        };
        if geometry.frustum_reads {
            return stop("the read of a part child with no cache");
        }
        let cached = self.cached_value(g);
        let (raw, second) = match (kind.0, dim, cached) {
            (2 | 12, RADIUS, Some(GeometryValue::Circle { radius, .. })) => (radius, false),
            (3, MAJOR_RADIUS, Some(GeometryValue::Ellipse { major_radius, .. })) => (major_radius, false),
            (3, MINOR_RADIUS, Some(GeometryValue::Ellipse { minor_radius, .. })) => (minor_radius, true),
            (16 | 17, PATTERN_VALUE, _) => match geometry.pattern {
                Some(data) => (data.value, false),
                None => return stop("a pattern with no pattern data"),
            },
            (18..=21 | 25, ..) => return stop("slot 129 or slot 87 of a parametric geometry"),
            _ => return stop("a geometry with no measured value"),
        };
        let view = self.bond_globals().view;
        if view.state.0 == 0 {
            return Ok(raw);
        }
        let mut slots = geometry.slots;
        if copy {
            slots.slots[view.state.slot()].set_identity();
            if let Some(t) = self.move_transform(g) {
                slots.apply(view.state, &t, false, view.angular, view.epsilon, view.renorm);
            }
        }
        let t = slots.read(view.state, view.angular, view.epsilon);
        let offset = if second { t.offset_2 } else { t.offset_1 };
        Ok(if offset != 0.0 { offset + raw } else { raw })
    }

    /// `DCM2_idimension_system::get_move_transform(g)` (0x6ff0e0): with the last command 4 or 7 of the partition of
    /// `g`, bit 5 of +488 ([`G_MOVED`]), and model changes with one node or more, the transform of the index of `g` in
    /// the model changes (`DCM2_model_changes::index`, 0x6f5e60). O(n) in the nodes of the model changes.
    fn move_transform(&self, g: Id<GNode>) -> Option<crate::model::transform::Transform2d> {
        let p = self.partition_of(g);
        let q = &self.partitions[p];
        if !matches!(q.last_command, 4 | 7) || self.g_nodes[g].flags & G_MOVED == 0 {
            return None;
        }
        let changes = q.model_changes.as_ref()?;
        let i = changes.nodes.iter().position(|&x| x == g)?;
        changes.transforms.get(i).copied()
    }

    /// `DCM2_internal_freedom::add(r)` (0x660bd0) of an r node of the port. O(1).
    ///
    /// Slot 82 of a plain or a lock r node (`renormalised`, 0x45bdd0) gives `false`. A rigid r node (+232 bit 0) with
    /// no variable (+128) merges a fixed constrained value (0x303b50) with its value (slot 95,
    /// `r_solved_value`), the scalar type of `f` (+208), and the index of the r node
    /// (`DCM2_r_node::internal_freedom_index`, 0x940720, [`crate::system::zero_radii::r_internal_freedom_index`]).
    /// Else slot 145 (`DCM2_r_node::non_rigid_value`, measured) is `true` for a dimension (`a_dimension`), because
    /// slot 76 (`hes_node`) is the base function. Then, because the object at the partition +3280 is null,
    /// `DCM2_constrained_freedom::partially_define` (0x3021d0) merges the state with 1. Measured with `gdb`: each
    /// call in the six COMSOL scenarios with circles and in `c8_fillet` is a RADIUS (or a pattern value) with no rigid
    /// bit, and it gives the state 1. The rigid radius 0 of `add_zero_radius_constraint` (0xa1eda0) gives the fixed
    /// value.
    ///
    /// # Errors
    ///
    /// None at this time: the result type is the type of the other callees of the make.
    pub fn add_r_node_to_internal_freedom(&mut self, f: Id<InternalFreedom>, r: Id<RNode>) -> Result<(), String> {
        let before = self.type_classes.freedoms[f].value.state;
        let node = &self.r_nodes[r];
        if node.rigid {
            if node.variable.is_none() {
                let index = crate::system::zero_radii::r_internal_freedom_index(node.kind);
                let value = self.r_solved_value(r);
                let resolutions = &self.globals.resolutions;
                let scalar = self.type_classes.freedoms[f].scalar;
                let fixed = ConstrainedValue::fixed(value, scalar, index, resolutions.linear, resolutions.angular);
                self.type_classes.freedoms[f].value.merge(&fixed);
            }
            self.contradict_members_after(f, before);
            return Ok(());
        }
        if a_dimension(node.kind) {
            let state = &mut self.type_classes.freedoms[f].value.state;
            *state = state.merge(FcState::PartiallyDefined);
        }
        self.contradict_members_after(f, before);
        Ok(())
    }

    /// The end of `DCM2_internal_freedom::add` (0x660bd0) and of `include` (0x65ea10): a change of the state of `f`
    /// from `before` to 5 calls [`Self::contradict_members`]. O(m) for m members.
    pub fn contradict_members_after(&mut self, f: Id<InternalFreedom>, before: FcState) {
        if before != FcState::Contradicted && self.type_classes.freedoms[f].value.state == FcState::Contradicted {
            self.contradict_members(f);
        }
    }

    /// For each member of `f` from the head with a type class (`DCM2_g_node::type_class()`, 0xb39120: the class of
    /// the full component of the geometry type, `g_comp`, in the active tt): `DCM2_type_class::force_contradicted`
    /// (0xb32a30, `overdefine_class`) and `now_contradicted` (0xb329d0: the byte +12 of the types tables
    /// becomes 1). O(m) for m members.
    pub fn contradict_members(&mut self, f: Id<InternalFreedom>) {
        let p = self.type_classes.freedoms[f].partition;
        let tt = self.active_tt(p);
        let members: Vec<Id<GNode>> = self.type_classes.freedoms[f].members.iter().map(|m| m.g).collect();
        for g in members {
            let comp = GComp::of_kind(self.geometry(g).kind);
            let Some(class) = self.type_classes.type_class_unchecked(g, comp, tt) else {
                continue;
            };
            self.overdefine_class(class);
            let c = &self.type_classes.classes[class];
            let key = (c.partition, c.tt);
            self.type_classes.tables.entry(key).or_default().contradicted = true;
        }
    }

    /// Slot 95 of a g node (`unmovable_without_dragged()`). O(1), or O(m) for a set.
    ///
    /// - A set g node (`DCM2_set_g_node::unmovable_without_dragged`, 0x95d720, the same slot in each set class):
    ///   [`Self::set_unmovable_without_dragged`].
    /// - Each other node (`DCM2_g_node::unmovable_without_dragged`, 0x5e66e0): `true` if [`Self::fixed_not_dragged`].
    ///   Else the slots 10 and 7 of the list of the node give its set (null for a partition list, thus `false`). A
    ///   member of a set gives slot 95 of its set.
    #[must_use]
    pub fn unmovable_without_dragged(&self, g: Id<GNode>) -> bool {
        if self.is_app_set(g) {
            return self.set_unmovable_without_dragged(g);
        }
        if self.fixed_not_dragged(g) {
            return true;
        }
        self.my_set(g)
            .is_some_and(|set| set != g && self.unmovable_without_dragged(set))
    }

    /// `DCM2_g_node::fixed_not_dragged()` (0x5e3640): a fixed node (+140 = 0) with no bit 27 of +488 (bit 3 of the
    /// byte +491) and the drag status 0, 4, or 9 or more (`ja` on the status, and on the status minus 5). O(1).
    #[must_use]
    pub fn fixed_not_dragged(&self, g: Id<GNode>) -> bool {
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
    /// For two different internal freedoms: `DCM2_constrained_value::merge` ([`ConstrainedValue::merge`]) of the two
    /// constrained values, and a change to the state 5 contradicts the members of `this`
    /// ([`Self::contradict_members_after`]). Then each equal intf node of `a1` from its head goes to the head of the
    /// members of `this` (slot 20, `DCM2_node::move_to_list(list, null)`), and its record entry gives `this`. Then
    /// slot 21 erases `a1` ([`Self::erase_internal_freedom`]). Measured with `gdb` in the equal radius of
    /// `x2_comsol_circles`: the states 0 and 1 give 1. In the CAD seed 21151, the states 3 (a fixed circle) and 1
    /// give 5.
    pub fn include_internal_freedom(&mut self, this: Id<InternalFreedom>, a1: Id<InternalFreedom>) {
        if this == a1 {
            return;
        }
        let before = self.type_classes.freedoms[this].value.state;
        let other = self.type_classes.freedoms[a1].value;
        self.type_classes.freedoms[this].value.merge(&other);
        self.contradict_members_after(this, before);
        let tt = self.type_classes.freedoms[a1].tt;
        let members = std::mem::take(&mut self.type_classes.freedoms[a1].members);
        for node in members {
            self.type_classes.freedoms[this].members.insert(0, node);
            self.type_classes.intf_nodes.insert((node.g, tt, node.index), this);
        }
        self.erase_internal_freedom(a1);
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
    /// `update_type_classes_from_constraints`. O(f²·m) for f internal freedoms and m members.
    ///
    /// With two internal freedoms or more, each internal freedom A from the head to the internal freedom before the
    /// tail compares itself with each internal freedom B after it, if A and B have constraints and the state 2 or 3.
    /// The constraints of an internal freedom are the sum, over its members, of slot 199 (`n_constraints(true)`) minus
    /// slot 200 (`n_internal_constraints`), and the test is that the sum is not 0. For A and B whose values can merge
    /// (`DCM2_constrained_value::can_be_merged`, [`ConstrainedValue::can_be_merged`]), the original can make an equal
    /// radius (`make_constraint` with the type 12, 44, or 45) between a fixed member of each (or the first member),
    /// refer to the private `merge_makes_constraint`. Measured with `gdb` in the CAD seeds 2297, 3370, 23936, and 29307:
    /// the major and the minor radius of a fixed ellipse have the state 3, and `can_be_merged` gives 0.
    ///
    /// # Errors
    ///
    /// For two internal freedoms whose values can merge and that make a constraint: the equal radius of the merge is
    /// not ported.
    pub fn merge_internal_freedom_list(&self, p: Id<Partition>, tt: u8) -> Result<(), String> {
        let Some(list) = self.type_classes.freedom_lists.get(&(p, tt)) else {
            return Ok(());
        };
        let freedoms = &list.freedoms;
        let constrained = |f: Id<InternalFreedom>| {
            let freedom = &self.type_classes.freedoms[f];
            let count: i32 = freedom
                .members
                .iter()
                .map(|m| self.n_constraints(m.g, true) - self.n_internal_constraints(m.g))
                .sum();
            count != 0 && matches!(freedom.value.state, FcState::Defined | FcState::Fixed)
        };
        for (i, &a) in freedoms.iter().enumerate().take(freedoms.len().saturating_sub(1)) {
            if !constrained(a) {
                continue;
            }
            for &b in &freedoms[i + 1..] {
                let values = (self.type_classes.freedoms[a].value, self.type_classes.freedoms[b].value);
                if constrained(b) && values.0.can_be_merged(&values.1) && self.merge_makes_constraint(a, b) {
                    return Err(
                        "the equal radius (make_constraint) of DCM2_internal_freedom_list::merge (0x660050) between two \
                         internal freedoms whose values can merge (task B.5, part t)"
                            .to_owned(),
                    );
                }
            }
        }
        Ok(())
    }

    /// The selection of the two geometries of `DCM2_internal_freedom_list::merge` (0x660050, decompiled lines 64 thru
    /// 180) for the internal freedoms `a` and `b` whose values can merge: `true` if the original makes an equal
    /// constraint (`make_constraint`). O(m) in the members.
    ///
    /// F1 is the first member of `a` (from the head) whose geometry is fixed (+140 is 0), and F2 the same for `b`. The
    /// dimension types (+68) of the first members of `a` and `b` give the type of the constraint: 12 (EQUAL_RADIUS) for
    /// two radii (3), 45 (EQUAL_MINOR_RADIUS) for two minor radii (11), and 44 (EQUAL_MAJOR_RADIUS) for two major radii
    /// (10). Other pairs make nothing. With F2 and two radii, the constraint occurs only if F1 is null: thus two fixed
    /// circles of the same radius make nothing (measured with `gdb` in the CAD seeds 6084, 9345, and 38035:
    /// `can_be_merged` gives 1 and no `make_constraint` follows). Each other pair of the same type makes the
    /// constraint.
    fn merge_makes_constraint(&self, a: Id<InternalFreedom>, b: Id<InternalFreedom>) -> bool {
        let fixed = |f: Id<InternalFreedom>| {
            self.type_classes.freedoms[f]
                .members
                .iter()
                .any(|m| self.g_nodes[m.g].fixed == FixedState::FIXED)
        };
        let (Some(first_a), Some(first_b)) = (
            self.type_classes.freedoms[a].members.first(),
            self.type_classes.freedoms[b].members.first(),
        ) else {
            return false;
        };
        let (dim_a, dim_b) = (first_a.dim, first_b.dim);
        if dim_a == 3 {
            dim_b == 3 && !(fixed(b) && fixed(a))
        } else {
            dim_a == dim_b && matches!(dim_a, 10 | 11)
        }
    }

    /// `DCM2_internal_freedom_list::prune()` (0x65ffb0) on the list of the active tt, at the decompiled line 2255 of
    /// `prune_overconstrained`: [`Self::prune_internal_freedom`] of each internal freedom from the head. O(f·m·r) for
    /// f internal freedoms, m members, and r radius bonds.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_internal_freedom`].
    pub fn prune_internal_freedom_list(&mut self, p: Id<Partition>) {
        let tt = self.active_tt(p);
        let Some(list) = self.type_classes.freedom_lists.get(&(p, tt)) else {
            return;
        };
        for f in list.freedoms.clone() {
            self.prune_internal_freedom(f);
        }
    }

    /// `DCM2_internal_freedom::prune()` (0x65ed10). O(m·r) for m members and r radius bonds.
    ///
    /// The function returns at once unless the state is 3. T is the angular resolution for the scalar type 1, else
    /// the linear resolution. The walk of the members from the head keeps the first value V (−999.0 before it):
    ///
    /// 1. A member that is unmovable (slot 94, `unmovable(false)`) or in a rigid set (`my_set(true)`) gives its
    ///    measured value M (geometry slot 49, `measured_internal_freedom`, of the geometry with its present
    ///    transform). The first value becomes V. Else, with `|M − V|` more than T (`jbe` at the compare), each member
    ///    gets `force_contradicted` ([`Self::contradict_members`]), and the walk stops. Else a first rigid r node goes onto the stack, or with
    ///    a first measured member the equivalence path between the two members gets its equal radius pruned. Then V
    ///    becomes M.
    /// 2. For another member, each of its first (active count) radius bonds with an r node of the type of the member,
    ///    with no variable and with the rigid bit, gives the value of the r node (slot 95, `r_solved_value`).
    ///    The first value becomes V, and the r node waits (v53). Else the r node goes onto the stack if `|value − V|`
    ///    is not more than T, and each member gets `force_contradicted` if it is (the walk continues).
    ///
    /// A measured member that agrees with V pushes the waiting r node onto the stack, if there is one, in place of
    /// the prune of the equivalence path. Then each r node of the stack, from the top, gets slot 58 (`prune(14)`:
    /// the passify of its radius bond and the status 11). With a waiting r node, `collect_constraint_loops(1)` makes
    /// a constraint loop for each of them. With a value each circular pattern member gets
    /// `prune_circular_pattern_angles(V)`. Measured with `gdb` in the CAD seeds 2297, 3370, 23936, 25461, and 29307:
    /// each internal freedom with the state 3 has one member, a fixed circle or a fixed ellipse, and its prune changes
    /// nothing.
    ///
    /// # Panics
    ///
    /// For the constraint loop of a waiting r node and for a circular pattern member (`prune_circular_pattern_angles`):
    /// task B.5, part t. And for a measured member with no measured value ([`Self::present_internal_freedom`]).
    pub fn prune_internal_freedom(&mut self, f: Id<InternalFreedom>) {
        let freedom = &self.type_classes.freedoms[f];
        if freedom.value.state != FcState::Fixed {
            return;
        }
        let resolutions = &self.globals.resolutions;
        let tolerance = if freedom.scalar != 0 {
            resolutions.angular
        } else {
            resolutions.linear
        };
        let members = freedom.members.clone();
        let mut value: Option<f64> = None;
        // The first measured member (v52), the first rigid r node that waits for a second value (v53), and the stack of
        // the redundant r nodes (a `Vec` with its top at the end).
        let mut first_member: Option<Id<GNode>> = None;
        let mut first_r: Option<Id<RNode>> = None;
        let mut redundant: Vec<Id<RNode>> = Vec::new();
        for member in &members {
            let g = member.g;
            if !self.unmovable(g) && self.my_rigid_set(g).is_none() {
                for r in self.rigid_r_nodes_of(g, member.dim) {
                    let v = self.r_solved_value(r);
                    match value {
                        None => {
                            first_r = Some(r);
                            value = Some(v);
                        }
                        Some(first) if jbe((v - first).abs(), tolerance) => redundant.push(r),
                        Some(_) => self.contradict_members(f),
                    }
                }
                continue;
            }
            let measured = self
                .present_internal_freedom(g, member.dim)
                .unwrap_or_else(|e| panic!("DCM2_internal_freedom::prune (0x65ed10) stops at {e}"));
            let Some(first) = value else {
                value = Some(measured);
                first_member = Some(g);
                continue;
            };
            if !jbe((measured - first).abs(), tolerance) {
                self.contradict_members(f);
                break;
            }
            if let Some(r) = first_r.take() {
                redundant.push(r);
                value = Some(measured);
                continue;
            }
            // `stack_equivalence_path(v52, g, DCM2_g_component(dim), stack, true, false, false)`: the first d node of
            // the type 12 (EQUAL_RADIUS) from the top of the stack gets slot 58 (`prune(14)`). The component of the
            // dimension types 3 and 10 is 2, and of 11 is 4 (0x5623e0).
            if let Some(from) = first_member {
                let comp = match member.dim {
                    3 | 10 => GComp(2),
                    11 => GComp(4),
                    dim => panic!(
                        "the component of the dimension type {dim} in DCM2_internal_freedom::prune (0x65ed10) comes \
                         with task B.5, part t"
                    ),
                };
                let equal = self
                    .equivalence_path(from, g, comp)
                    .into_iter()
                    .find(|&d| self.d_nodes[d].kind == crate::model::ConstraintKind::EQUAL_RADIUS);
                if let Some(d) = equal {
                    assert!(
                        self.d_nodes[d].equal.is_none(),
                        "DCM2_d_node::prune (0x4145f0) of an EQUAL_RADIUS with a helper object (+288) in \
                         DCM2_internal_freedom::prune (0x65ed10) comes with task B.5, part t"
                    );
                    self.prune_without_t_nodes(d, crate::model::NodeStatus::Pruned);
                }
            }
            value = Some(measured);
        }
        // LABEL_19: each r node of the stack, from the top, gets slot 58 (`prune(14)`, `DCM2_r_node::prune` 0x942a40).
        while let Some(r) = redundant.pop() {
            let bond = self.r_nodes[r].bond;
            self.passify_radius_bond(bond);
            self.set_r_status(r, R_PRUNED);
            if let Some(first) = first_r {
                let p = self.partition_of(self.r_nodes[first].g_node);
                assert!(
                    !self.collect_constraint_loops(p, 1),
                    "the constraint loop of DCM2_internal_freedom::prune (0x65ed10) comes with task B.5, part t"
                );
            }
        }
        if value.is_some() {
            assert!(
                members
                    .iter()
                    .all(|m| self.geometry(m.g).kind != GeometryKind::CIRCULAR_PATTERN),
                "prune_circular_pattern_angles of DCM2_internal_freedom::prune (0x65ed10) comes with task B.5, part t"
            );
        }
    }

    /// The r nodes of the first (active count) radius bonds of `g`, from the head, with the type `dim`, no variable
    /// (+128), and the rigid bit (+232 bit 0). O(r) for r radius bonds.
    fn rigid_r_nodes_of(&self, g: Id<GNode>, dim: i32) -> Vec<Id<RNode>> {
        let mut out = Vec::new();
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return out;
        };
        let mut h = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let Some(cur) = h else { break };
            let rn = self.radius_bonds[cur].r_node;
            let r = &self.r_nodes[rn];
            if r.kind.0 == dim && r.variable.is_none() && r.rigid {
                out.push(rn);
            }
            h = self.radius_bonds[cur].links.next();
            i += 1;
        }
        out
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
    /// The errors of [`Self::verify_equal_intf_node`].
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
        self.include_internal_freedom(f1, f2);
        if a1 {
            self.merge_internal_freedom_dependent_classes(p, f1, tt);
        }
        Ok(())
    }

    /// The tail of the equivalences of a circle and of an ellipse in `DCM2_d_node::update_type_classes` (0x2802a0,
    /// the code at 0x280a2b): `verify_equal_intf_node(dim)` of `g1`, then of `g2`, then the internal freedom of `g1`
    /// includes the internal freedom of `g2` (`DCM2_internal_freedom::include`, 0x65ea10). O(m) for m members.
    ///
    /// # Errors
    ///
    /// The errors of [`Self::verify_equal_intf_node`].
    pub fn include_internal_freedoms_of_type(
        &mut self,
        p: Id<Partition>,
        tt: u8,
        g1: Id<GNode>,
        g2: Id<GNode>,
        dim: i32,
    ) -> Result<(), String> {
        let f1 = self.verify_equal_intf_node(p, g1, dim, tt)?;
        let f2 = self.verify_equal_intf_node(p, g2, dim, tt)?;
        self.include_internal_freedom(f1, f2);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{
        ConstrainedValue, EqualIntfNode, FcState, GComp, GNode, GeometryValue, Id, RADIUS,
        constrainable_internal_freedom_type, d_type, intf_index, n_constrainable_internal_freedoms,
    };
    use crate::model::kinds::GeometryKind;
    use crate::system::pre_resolve_general::prg::tests::{Model, scenario};

    /// The constructor of three values (0x3038d0): the state 3 needs T > |b − a| and T > |c − a| (`comisd`), else
    /// the state 2. A NaN gives 2. The scalar type 1 takes the angular tolerance. A merge of the state 2 into a free
    /// value copies it, and a merge of the state 3 into the state 2 gives 5 (`DCM2_merge_fcs`).
    #[test]
    fn three_values_give_the_state_2_or_3() {
        let (linear, angular) = (1.0e-8, 1.0e-10);
        let v = |values, scalar| ConstrainedValue::three(values, scalar, -1, linear, angular);
        assert_eq!(v([1.0, 1.0 + 5.0e-9, 1.0], 0).state, FcState::Fixed);
        assert_eq!(v([1.0, 1.0 + 5.0e-9, 1.0], 1).state, FcState::Defined);
        assert_eq!(v([1.0, 1.0, 1.0 + 2.0e-8], 0).state, FcState::Defined);
        assert_eq!(v([1.0, f64::NAN, 1.0], 0).state, FcState::Defined);
        let defined = v([1.0, 2.0, 3.0], 0);
        let mut free = ConstrainedValue::new(0, linear, angular);
        free.merge(&defined);
        assert_eq!(free, defined);
        free.merge(&v([1.0; 3], 0));
        assert_eq!(free.state, FcState::Contradicted);
    }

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

    /// A constrained value with the state `state`, the scalar type 0, the tolerance 1e-8, and the values `v`
    fn value(state: FcState, v: f64) -> ConstrainedValue {
        ConstrainedValue {
            state,
            ..ConstrainedValue::fixed(v, 0, -1, 1.0e-8, 1.0e-6)
        }
    }

    #[test]
    fn the_merge_of_two_constrained_values() {
        use FcState::{Contradicted, Defined, Fixed, Free, Frozen, PartiallyDefined};
        let merged = |a: ConstrainedValue, b: ConstrainedValue| {
            let mut a = a;
            a.merge(&b);
            a
        };
        assert_eq!(
            merged(value(Free, 0.0), value(PartiallyDefined, 0.0)).state,
            PartiallyDefined
        );
        assert_eq!(merged(value(Defined, 1.0), value(Fixed, 1.0)).state, Contradicted);
        assert_eq!(merged(value(Frozen, 1.0), value(Frozen, 1.0)).state, Contradicted);
        assert_eq!(
            merged(value(PartiallyDefined, 0.0), value(Fixed, 0.9)).state,
            Contradicted
        );
        // The states 0, 1, and 5 copy a value with the state 2 thru 4.
        assert_eq!(
            merged(ConstrainedValue::new(0, 1.0e-8, 1.0e-6), value(Fixed, 0.9)),
            value(Fixed, 0.9)
        );
        assert_eq!(merged(value(Free, 0.0), value(Defined, 0.9)), value(Defined, 0.9));
        // The states (3, 3) and (2, 2) compare the values with the tolerance.
        assert_eq!(merged(value(Fixed, 0.9), value(Fixed, 0.9 + 1.0e-9)).state, Fixed);
        assert_eq!(
            merged(value(Fixed, 0.9), value(Fixed, 0.9 + 1.0e-8)).state,
            Contradicted
        );
        assert_eq!(merged(value(Fixed, 0.9), value(Fixed, f64::NAN)).state, Contradicted);
        assert_eq!(merged(value(Defined, 0.9), value(Defined, 0.9)).state, Defined);
        let mut other = value(Defined, 0.9);
        other.values[2] = 1.0;
        assert_eq!(merged(value(Defined, 0.9), other).state, Contradicted);
    }

    #[test]
    fn two_constrained_values_can_be_merged() {
        use FcState::{Contradicted, Fixed, Free, PartiallyDefined};
        assert!(value(Fixed, 0.9).can_be_merged(&value(Fixed, 0.9)));
        assert!(!value(Fixed, 1.25).can_be_merged(&value(Fixed, 0.6)));
        assert!(!value(Fixed, 0.9).can_be_merged(&value(PartiallyDefined, 0.0)));
        assert!(value(Free, 0.0).can_be_merged(&value(PartiallyDefined, 0.0)));
        assert!(!value(Contradicted, 0.0).can_be_merged(&value(Free, 0.0)));
        let angular = ConstrainedValue::fixed(0.9, 1, -1, 1.0e-8, 1.0e-6);
        assert_eq!(
            angular.tolerance, 1.0e-6,
            "the scalar type 1 takes the angular resolution"
        );
        assert!(!angular.can_be_merged(&value(Fixed, 0.9)), "two scalar types");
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
        assert_eq!(
            (f.number, f.value.state, f.scalar),
            (1, FcState::Free, 0),
            "no radius bond"
        );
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
        s.type_classes.freedoms[f2].value.state = FcState::PartiallyDefined;
        assert_eq!(
            s.verify_equal_intf_node(main, g[6], 3, 0),
            Ok(f1),
            "the second call finds the node"
        );
        s.include_internal_freedom(f1, f1);
        s.include_internal_freedom(f1, f2);
        let f = &s.type_classes.freedoms[f1];
        assert_eq!(f.value.state, FcState::PartiallyDefined);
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
        s.type_classes.freedoms[f1].value.state = FcState::Fixed;
        assert!(s.merge_internal_freedom_list(main, 0).is_ok(), "one internal freedom");
    }

    /// Change the fixed point `x` of [`with_a_circle`] to a fixed circle with the radius `r` in its cache
    fn fixed_circle(s: &mut crate::system::System<crate::system::test_app::TestApp>, x: Id<GNode>, r: f64) {
        let geometry = s.geometry_mut(x);
        geometry.kind = GeometryKind::CIRCLE;
        geometry.cached = Some(GeometryValue::Circle {
            centre: d3u::geom::Vec2::new(0.0, 0.0),
            radius: r,
        });
    }

    #[test]
    fn a_fixed_circle_gives_its_internal_freedom_the_measured_radius() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        assert!(s.unmovable_without_dragged(g[0]), "the fixed point 1");
        assert!(!s.unmovable_without_dragged(g[6]), "the free circle");
        fixed_circle(&mut s, g[0], 0.9);
        assert_eq!(s.measured_internal_freedom(g[0], RADIUS), Ok(0.9));
        assert!(
            s.measured_internal_freedom(g[0], 11).is_err(),
            "no MINOR_RADIUS of a circle"
        );
        let f = s.verify_equal_intf_node(main, g[0], RADIUS, 0).expect("a fixed circle");
        let freedom = &s.type_classes.freedoms[f];
        assert_eq!(freedom.number, 1);
        assert_eq!(freedom.value, ConstrainedValue::fixed(0.9, 0, -1, 1.0e-8, 1.0e-6));
        // A second add of the same value keeps the state 3.
        assert_eq!(s.verify_equal_intf_node(main, g[0], RADIUS, 0), Ok(f));
        assert_eq!(s.type_classes.freedoms[f].value.state, FcState::Fixed);
        // The prune of one measured member changes nothing.
        s.prune_internal_freedom_list(main);
        assert_eq!(s.type_classes.freedoms[f].value.state, FcState::Fixed);
        assert!(!s.type_classes.tables.get(&(main, 0)).is_some_and(|t| t.contradicted));
    }

    #[test]
    fn two_fixed_circles_with_different_radii_contradict_their_internal_freedom() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        fixed_circle(&mut s, g[0], 0.9);
        fixed_circle(&mut s, g[1], 1.2);
        let f1 = s.verify_equal_intf_node(main, g[0], RADIUS, 0).expect("a fixed circle");
        let f2 = s.verify_equal_intf_node(main, g[1], RADIUS, 0).expect("a fixed circle");
        assert!(
            s.merge_internal_freedom_list(main, 0).is_ok(),
            "no constraint, thus no equal radius"
        );
        s.include_internal_freedom(f1, f2);
        assert_eq!(s.type_classes.freedoms[f1].value.state, FcState::Contradicted);
        // The prune of the state 3 with two different measured values contradicts the members.
        s.type_classes.freedoms[f1].value.state = FcState::Fixed;
        s.prune_internal_freedom_list(main);
        assert_eq!(
            s.type_classes.freedoms[f1].value.state,
            FcState::Fixed,
            "the classes change, not F"
        );
    }

    /// Two fixed circles of the same radius make no equal radius in the merge. A free member of the second internal
    /// freedom makes it.
    #[test]
    fn two_fixed_radii_make_no_equal_radius_in_the_merge() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        fixed_circle(&mut s, g[0], 0.9);
        fixed_circle(&mut s, g[1], 0.9);
        let f1 = s.verify_equal_intf_node(main, g[0], RADIUS, 0).expect("a fixed circle");
        let f2 = s.verify_equal_intf_node(main, g[1], RADIUS, 0).expect("a fixed circle");
        assert!(!s.merge_makes_constraint(f1, f2));
        s.g_nodes[g[1]].fixed = crate::system::nodes::FixedState::FREE;
        assert!(s.merge_makes_constraint(f1, f2));
        s.type_classes.freedoms[f2].members[0].dim = 11;
        assert!(!s.merge_makes_constraint(f1, f2), "a radius and a minor radius");
    }

    /// Two measured members with the same value and no equivalence path between them: no EQUAL_RADIUS to prune, and
    /// no contradiction.
    #[test]
    fn two_equal_measured_values_with_no_path_change_nothing() {
        let (mut s, g, ..) = with_a_circle();
        let main = s.main;
        fixed_circle(&mut s, g[0], 0.9);
        fixed_circle(&mut s, g[1], 0.9);
        let f1 = s.verify_equal_intf_node(main, g[0], RADIUS, 0).expect("a fixed circle");
        let f2 = s.verify_equal_intf_node(main, g[1], RADIUS, 0).expect("a fixed circle");
        s.include_internal_freedom(f1, f2);
        assert_eq!(s.type_classes.freedoms[f1].value.state, FcState::Fixed);
        let statuses: Vec<i32> = s.d_nodes.iter().map(|(_, d)| d.status).collect();
        s.prune_internal_freedom_list(main);
        let after: Vec<i32> = s.d_nodes.iter().map(|(_, d)| d.status).collect();
        assert_eq!(statuses, after);
    }
}
