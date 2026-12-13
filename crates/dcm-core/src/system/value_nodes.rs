//! The value g nodes (task C.1pj): `DCM2_value_g_node` and its subclasses as g nodes with an optional data box.
//!
//! # What a value g node is in the original
//!
//! A value g node holds one number (or one 2D vector) that several other nodes must share. It is a g node of the type
//! 13 (`NUMBER`) with no application pointer, at the head of the unknown list (+56) of its partition, and its bonds go
//! to the nodes whose value it holds. The classes (vtables from `dcu2d_classes.json`):
//!
//! - `DCM2_value_g_node` (0x218 bytes, vtable 0xe2f2d0, constructor 0xb7b1f0): the base. It writes the dimension type
//!   (+528), the verify state (+532) = 0, the identity class (+144) = 0, and the concentric class (+152) = 0. Its
//!   own slots are the resolve (`resolvable`, `mark_resolved`, `resolve`, `resolvable_in_subdiagram`), the transforms
//!   (`invert_transform`, `reset_geometry_transform`, `reset_geometry_for_compute`, `initialise_for_resolve`), and the
//!   slots 367 thru 374 (`initialise_value`, `effectively_fixed`, `make_equal`, `equal_valued`, `symmetric`, `verify`,
//!   `prune`, `imply_equivalences`).
//! - `DCM2_scalar_value_g_node` (0x238 bytes, vtable 0xe155c8, constructors 0x953cf0 and 0x953dc0): a value with a
//!   `DCM2_scalar_freedom` (0x88 bytes, the type 13) as its geometry. It writes the fixed value (+536) = 0, the byte
//!   +544 (the value comes from an ic node at +552) = 0, and +552 = +560 = null. The equal derivatives with t nodes
//!   make one for each `DCM2_t_equal_derivative_d_node` (`make_value_g_node`, from `activate`, 0xaf70b0).
//! - `DCM2_t_value_g_node` (0x240 bytes, vtable 0xe2d180, constructor 0xb2ffe0): a scalar value of the dimension type
//!   71 (`T_VALUE`) with the curve (+568). It holds the parameter of each t node of one class of equal t values on that
//!   curve: `DCM2_t_node::make_equal_t_value` (0xb04690) and the rules of `DCM2_make_t_node_implications` make it.
//! - `DCM2_vec_2d_value_g_node` (vtable 0xe30a88): a 2D vector value. No path of the port makes one.
//! - `DCM2_curvature_value_g_node` (vtable 0xda9858): a subclass of the base for the equal curvatures. No path of the
//!   port makes one.
//!
//! # The graph of the t values
//!
//! `make_equal_to` (0xb00aa0) joins a t node T to its t value g node V with an `EQUAL_T` d node (the type 72, the
//! constructor 0x405390) in the system dimension list (+144): the first bond on T, the second on V. Thus slot 287
//! (`t_value_g_node`) of the g node at the other end of a bond of T finds V (`my_t_value_h`, 0xb00cf0). Two t nodes
//! with equal values share one V. Two values on curves of different classes get an `EQUAL_T` d node between the two
//! values (`make_equal_t_value`, the constructor 0x405980), and two values on one curve merge: `make_equal` (slot 369,
//! 0xb7a690) moves the bonds of the second value to the first, erases a d node between the two, and the second value
//! stays in the unknown list with no bond until the clean up erases it.
//!
//! # How the port fits them
//!
//! A value g node is a [`GNode`] with the type 13, as the original has it: the same arena, the same lists, and the
//! same bonds. The data of the subclasses (+528 and after, and the value of the scalar freedom) goes into one optional
//! field of the g node ([`GNode::value_node`]), as the t nodes ([`super::t_nodes`]) and the star nodes do. The class
//! is the enum [`ValueKind`] in place of the vtables: a slot that differs is an explicit branch at its caller. Thus
//! each walk of the port that knows the g nodes, the d nodes, and the bonds also walks the value g nodes, and no second
//! graph exists.
//!
//! # What the port has
//!
//! - The construction of a t value g node (`make_t_value_g_node`, 0xb044f0), its initialise (slot 194, 0x952a30, with
//!   `initialise_value`, 0x952e10, and `update_caches`, 0xb7b2b0), and its join to a t node (`make_equal_to`).
//! - `verify_t_value_g_node` (0xb04590), `my_t_value_h` (0xb00cf0), `my_t_value` (0xb00e00), and
//!   `make_equal_t_value` (0xb04690) with the merge of two values (`DCM2_t_value_g_node::make_equal`, 0xb2fa40, and
//!   `DCM2_value_g_node::make_equal`, 0xb7a690) and `DCM2_type_class::process_frozen_t` (0xb2f760).
//! - The value slots of a scalar value: `value` (slot 380, 0x952cb0), `set_start_value` (slot 376, 0x952d30),
//!   `set_value` (slot 377, 0x952cf0), `set_fixed_value` (slot 378, 0x954fe0), and `value_from` (slot 375) of a t
//!   value (0xb2fbb0).
//! - The slots 372 (`verify`) and 374 (`imply_equivalences`) in the module `t_nodes::ted_imply`.
//!
//! The other slots of the classes are named stops at their callers.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, GNode, Geometry};
use super::type_classes::{GComp, TypeClass};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::scalar_freedom;
use crate::model::status::TStatus;
use crate::model::vector_freedom::VectorFreedom;

/// The task of the value g nodes, for the texts of the named stops.
pub const TASK: &str = "C.1pj";

/// The class of a value g node: the vtable that its constructor writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ValueKind {
    /// `DCM2_scalar_value_g_node` (0x238 bytes, vtable 0xe155c8)
    Scalar,
    /// `DCM2_t_value_g_node` (0x240 bytes, vtable 0xe2d180)
    T,
    /// `DCM2_curvature_value_g_node` (0x2d0 bytes, vtable 0xda9858, constructor 0x31eeb0): a scalar value of the type
    /// 75 (`T_CURVATURE`) with a second `DCM2_scalar_freedom` (+576) for the reciprocal of the value. The equal
    /// curvatures with t nodes make it (`make_value_g_node`, 0xaf53a0).
    Curvature,
    /// `DCM2_vec_2d_value_g_node` (0x248 bytes, vtable 0xe30a88, constructor 0xb815a0): a 2D vector value of the type
    /// 76 (`TANGENT_VEC`) or 77 (`TANGENT_VEC_DERIVATIVE`) with a `DCM2_vec_2d_freedom` (the type 14) as its geometry.
    /// The equal first and second derivatives with t nodes make it (`make_value_g_node`, 0xaf53a0).
    Vector,
}

/// The data of a value g node: the fields +528 thru +575 of the classes, and the value of its geometry, a
/// `DCM2_scalar_freedom` (0x88 bytes, constructor 0x59a3b0) of the type 13.
#[derive(Clone, Debug)]
pub struct ValueNodeData {
    /// The class of the node
    pub kind: ValueKind,
    /// The dimension type (+528): 71 (`T_VALUE`) for a t value, the type of the d node for a scalar value
    pub dimension_type: ConstraintKind,
    /// The verify state (+532): the constructor writes 0. `DCM2_scalar_value_g_node::verify` (0x953510) writes 0, 3,
    /// 4, and 5 (5: the values contradict).
    pub state: i32,
    /// The fixed value (+536): the constructor writes 0.0, and `set_fixed_value` (slot 378, 0x954fe0) writes it.
    /// `DCM2_scalar_value_g_node::initialise` (0x952a30) gives it to `set_start_value`.
    pub fixed_value: f64,
    /// The curve of a t value (+568): slot 377 (`parametric`) of the t node that made the value. `None` for a scalar
    /// value.
    pub curve: Option<Id<GNode>>,
    /// The start value of the scalar freedom (+56 of the geometry). The constructor writes 0.
    pub start: f64,
    /// The five transforms of the scalar freedom (+64 thru +96), refer to [`crate::model::scalar_freedom`]. The
    /// constructor writes 0.
    pub transforms: [f64; 5],
    /// The byte +128 of the scalar freedom (`undo_for_dynamic`): the constructor writes the dword 1
    pub undo_for_dynamic: bool,
    /// The dword +568 of a curvature value: 1 if the first freedom holds the radius and the second freedom the
    /// curvature. The constructor writes 0, and only `set_is_curvature` (0x31ef80) of the numeric rows writes it.
    pub radius_first: bool,
    /// The start value of the second scalar freedom (+576 +56) of a curvature value
    pub second_start: f64,
    /// The five transforms of the second scalar freedom (+576 +64 thru +96) of a curvature value
    pub second_transforms: [f64; 5],
    /// The byte +712 of a curvature value: `DCM2_curvature_value_g_node::set_fixed_value` (0x31e970) writes 1 if
    /// +568 ([`Self::radius_first`]) is 0, thus the fixed value is a curvature. The numeric
    /// `initialise_variable` (0x31ebf0) reads it.
    pub fixed_is_curvature: bool,
    /// The `DCM2_vec_2d_freedom` (+208) of a vector value: its start vector and its transforms. The constructor writes
    /// (0, 0).
    pub vector: VectorFreedom,
    /// The fixed vector (+536) of a vector value: the constructor writes (0, 0), and `verify` (0xb804c0) writes it.
    /// The byte +552 (the value comes from an ic node at +560) is 0: no path of the port sets it.
    pub fixed_vector: Vec2,
    /// The vector +568 of a vector value: the constructor and `initialise` (0xb80790) write (0, 0). The numeric
    /// value (`numerical_value(true)`, 0xb81c30) of a fixed node adds it.
    pub vector_offset: Vec2,
}

impl ValueNodeData {
    /// The data of a new value g node of the class `kind` with the dimension type `dimension_type`: the writes of the
    /// constructors. O(1).
    #[must_use]
    pub const fn new(kind: ValueKind, dimension_type: ConstraintKind, curve: Option<Id<GNode>>) -> Self {
        Self {
            kind,
            dimension_type,
            state: 0,
            fixed_value: 0.0,
            curve,
            start: 0.0,
            transforms: [0.0; 5],
            undo_for_dynamic: true,
            radius_first: false,
            second_start: 0.0,
            second_transforms: [0.0; 5],
            fixed_is_curvature: false,
            vector: VectorFreedom {
                start: [0.0; 2],
                transforms: [[0.0; 5]; 2],
                undo_for_dynamic: true,
            },
            fixed_vector: Vec2::ZERO,
            vector_offset: Vec2::ZERO,
        }
    }
}

/// Stop at a slot of a scalar value (`slot`) on a vector value: the slot of `DCM2_vec_2d_value_g_node` takes a vector
/// or has no such slot, and the caller has no vector path.
///
/// # Panics
///
/// For a vector value.
#[track_caller]
fn assert_scalar(data: Option<&ValueNodeData>, slot: &str) {
    assert!(
        data.is_none_or(|d| d.kind != ValueKind::Vector),
        "the scalar {slot} of a DCM2_vec_2d_value_g_node (vtable 0xe30a88) has no port (task {TASK})"
    );
}

/// Stop with the name and the address of a function of the original that reads or changes value g nodes, which the
/// port does not have yet.
///
/// # Panics
///
/// Always.
#[track_caller]
pub(crate) fn value_node_stop(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of a value g node has no port (task {TASK})")
}

impl<F: Application> System<F> {
    /// The data of the value g node `v`, or `None` for each other g node. O(1).
    #[must_use]
    pub fn value_node(&self, v: Id<GNode>) -> Option<&ValueNodeData> {
        self.g_nodes[v].value_node.as_deref()
    }

    /// The data of the value g node `v`.
    ///
    /// # Panics
    ///
    /// If `v` is not a value g node.
    pub(crate) fn value_data_mut(&mut self, v: Id<GNode>) -> &mut ValueNodeData {
        self.g_nodes[v]
            .value_node
            .as_deref_mut()
            .expect("a value g node has its data")
    }

    /// Slot 287 (`t_value_g_node`) of the g node `g`: the node itself for a `DCM2_t_value_g_node` (0xb30110), else
    /// null (the base function 0x270bf0). O(1).
    #[must_use]
    pub fn t_value_g_node(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.value_node(g).filter(|v| v.kind == ValueKind::T).map(|_| g)
    }

    /// Slot 380 (`value`) of the scalar value `v`: `DCM2_scalar_value_g_node::value` (0x952cb0). The byte +544 is 0
    /// in the port, thus the value of the scalar freedom in the present apply state (`DCM2_scalar_freedom::value(1)`,
    /// 0x59a650). O(1).
    ///
    /// `DCM2_curvature_value_g_node::value` (0x31e9b0) reads the second freedom (+576, `value(1)`) with +568 set, else
    /// the base function.
    ///
    /// # Panics
    ///
    /// If `v` is not a value g node.
    #[must_use]
    pub fn scalar_value_of(&self, v: Id<GNode>) -> f64 {
        let data = self.value_node(v).expect("a value g node has its data");
        assert!(
            data.kind != ValueKind::Vector,
            "slot 380 (value) of a scalar value on a DCM2_vec_2d_value_g_node (0xb81bd0) has no port (task {TASK})"
        );
        let state = self.globals.apply_state;
        if data.kind == ValueKind::Curvature && data.radius_first {
            return scalar_freedom::value(data.second_start, &data.second_transforms, state);
        }
        scalar_freedom::value(data.start, &data.transforms, state)
    }

    /// `DCM2_vec_2d_value_g_node::value()` (0xb81bd0) and `vec_2d_value()` (0xb80b30) of the vector value `v`: the
    /// byte +552 is 0 in the port, thus `DCM2_vec_2d_freedom::value(true)` (0x59ac40) in the present apply state.
    /// O(1).
    ///
    /// # Panics
    ///
    /// If `v` is not a value g node.
    #[must_use]
    pub fn vector_value_of(&self, v: Id<GNode>) -> Vec2 {
        let data = self.value_node(v).expect("a value g node has its data");
        data.vector.value(self.globals.apply_state)
    }

    /// `DCM2_vec_2d_value_g_node::set_vec_2d_value(x)` (0xb80770) of the vector value `v`: with the byte +552 clear,
    /// `DCM2_vec_2d_freedom::set_value(x, false)` (0x59ad00) in the present apply state. O(1).
    pub(crate) fn vector_value_set_value(&mut self, v: Id<GNode>, x: Vec2) {
        let state = self.globals.apply_state;
        self.value_data_mut(v).vector.set_value(state, x);
    }

    /// The two values of the freedoms of the curvature value `v` for the value `x` (the code of
    /// `DCM2_curvature_value_g_node::set_start_value`, 0x31ea50, `set_value`, 0x31eb20, and `values`, 0x31f030):
    /// x and its reciprocal r, swapped with +568 set. O(1).
    ///
    /// With Lg the linear accuracy of the freedom (+584 → +88, the g2 globals): `comisd Lg, |x|` with `ja` gives
    /// r = ±1/Lg with the sign of x (`cmpltsd` against 0 and `blendvpd`), else r = 1/x. Thus a NaN gives 1/x.
    fn curvature_pair(&self, v: Id<GNode>, x: f64) -> (f64, f64) {
        let lg = self.globals.linear_accuracy;
        let r = if lg > x.abs() {
            let r = 1.0 / lg;
            if x < 0.0 { -r } else { r }
        } else {
            1.0 / x
        };
        if self.value_node(v).is_some_and(|data| data.radius_first) {
            (r, x)
        } else {
            (x, r)
        }
    }

    /// Slot 376 (`set_start_value`) of the scalar value `v`: `DCM2_scalar_value_g_node::set_start_value` (0x952d30).
    /// The byte +544 is 0, thus `DCM2_scalar_freedom::set_start_value` (0x59a400) writes the start value. O(1).
    ///
    /// A curvature value (`DCM2_curvature_value_g_node::set_start_value`, 0x31ea50) writes the two values of
    /// [`Self::curvature_pair`]: the first into the base freedom, the second into the second freedom (+576).
    pub(crate) fn scalar_value_set_start_value(&mut self, v: Id<GNode>, x: f64) {
        assert_scalar(self.value_node(v), "set_start_value");
        if self.value_node(v).is_some_and(|data| data.kind == ValueKind::Curvature) {
            let (a, b) = self.curvature_pair(v, x);
            let data = self.value_data_mut(v);
            data.start = a;
            data.second_start = b;
            return;
        }
        self.value_data_mut(v).start = x;
    }

    /// Slot 377 (`set_value`) of the scalar value `v`: `DCM2_scalar_value_g_node::set_value` (0x952cf0). The byte +544
    /// is 0, thus `DCM2_scalar_freedom::set_value(x, false)` (0x59a410) in the present apply state. O(1).
    ///
    /// A curvature value (`DCM2_curvature_value_g_node::set_value`, 0x31eb20) writes the two values of
    /// [`Self::curvature_pair`] into the two freedoms with `set_value(x, false)`.
    pub(crate) fn scalar_value_set_value(&mut self, v: Id<GNode>, x: f64) {
        assert_scalar(self.value_node(v), "set_value");
        let state = self.globals.apply_state;
        if self.value_node(v).is_some_and(|data| data.kind == ValueKind::Curvature) {
            let (a, b) = self.curvature_pair(v, x);
            let data = self.value_data_mut(v);
            scalar_freedom::set_value(data.start, &mut data.transforms, state, a);
            scalar_freedom::set_value(data.second_start, &mut data.second_transforms, state, b);
            return;
        }
        let data = self.value_data_mut(v);
        scalar_freedom::set_value(data.start, &mut data.transforms, state, x);
    }

    /// Slot 378 (`set_fixed_value`) of the scalar value `v`: `DCM2_scalar_value_g_node::set_fixed_value` (0x954fe0)
    /// writes the fixed value (+536). O(1).
    ///
    /// A curvature value (`DCM2_curvature_value_g_node::set_fixed_value`, 0x31e970) with the byte +544 clear (always
    /// in the port) also writes the byte +712: 1 if +568 is 0.
    pub(crate) fn scalar_value_set_fixed_value(&mut self, v: Id<GNode>, x: f64) {
        let data = self.value_data_mut(v);
        data.fixed_value = x;
        if data.kind == ValueKind::Curvature {
            data.fixed_is_curvature = !data.radius_first;
        }
    }

    /// Slot 375 (`value_from(h, status)`) of the value `v` with its bond `h`: the value that the node at the other
    /// end of `h` gives, and its t status. O(1).
    ///
    /// `DCM2_t_value_g_node::value_from` (0xb2fbb0) reads slot 336 (`scalar_value`) of the other node, and its t status
    /// (`DCM2_g_node::t_status`, 0x5f5480). The other node of a bond of a t value is a t node or a t value: slot 336 of
    /// a t node is `DCM2_t_node::scalar_value` (0x769250), thus slot 382 (`value`, 0xafde80), the value of its scalar
    /// freedom in the present apply state. Slot 336 of a scalar value is `scalar_value` (0x31f1f0), thus slot 380.
    ///
    /// A scalar value that is not a t value takes `DCM2_scalar_value_g_node::value_from` (0x952ad0,
    /// [`Self::ted_value_from`]) with the status 2.
    ///
    /// # Panics
    ///
    /// For another node at the other end of a bond of a t value, and for the panics of [`Self::ted_value_from`].
    pub(crate) fn value_from(&self, v: Id<GNode>, h: Id<Bond>) -> (f64, TStatus) {
        let data = self.value_node(v).expect("a value g node has its data");
        if data.kind != ValueKind::T {
            return (self.ted_value_from(h), TStatus::Exact);
        }
        let other = self.other_node(h);
        let value = if let Some(t) = self.g_nodes[other].t_node.as_deref() {
            scalar_freedom::value(t.start, &t.transforms, self.globals.apply_state)
        } else if self.value_node(other).is_some() {
            self.scalar_value_of(other)
        } else {
            value_node_stop(
                "slot 336 (scalar_value) of a node that is not a t node at a bond of DCM2_t_value_g_node::value_from",
                0xb2_fbb0,
            );
        };
        (value, self.t_status(other))
    }

    /// Slot 336 (`scalar_value`) of an end of an `EQUAL_T` d node: the value of the scalar freedom of a t node (slot
    /// 382, 0xafde80) or of a value g node (slot 380) in the present apply state. O(1).
    ///
    /// # Panics
    ///
    /// For a node that is neither a t node nor a value g node.
    fn equal_t_end_value(&self, g: Id<GNode>) -> f64 {
        if let Some(t) = self.g_nodes[g].t_node.as_deref() {
            return scalar_freedom::value(t.start, &t.transforms, self.globals.apply_state);
        }
        if self.value_node(g).is_some() {
            return self.scalar_value_of(g);
        }
        value_node_stop("slot 336 (scalar_value) of an end of an EQUAL_T d node", 0x40_f150);
    }

    /// Slot 107 (`satisfied`) of an `EQUAL_T` d node `d` (the type 72). O(p²) in the degree of a spline.
    ///
    /// - `DCM2_application_equal_t_node::satisfied` (0xaf7510): slot 197 (`initialise_after_constraints`) of the two t
    ///   nodes, then `DCM2_t_node::value_equal_to(tact, toth)` ([`Self::t_value_equal_to`]).
    /// - The case 72 of `DCM2_d_node::satisfied` (0x40f150, the decompiled line 1256): the two ends are not geometries,
    ///   thus no transform of the ends precedes it. With V1 and V2 the values of the two ends (slot 336): a t node at
    ///   the first end gives `value_equal_to(DCM2_parameter(2, V2))` ([`Self::t_value_equal_to_value`]). Else the
    ///   first end is a t value, and `DCM2_geometry::safe_parameter_values_equal(V1, V2)` of its curve (+568) decides.
    ///
    /// # Panics
    ///
    /// For a t node of an application `EQUAL_T` with no start value (slot 197 changes the node), and for two t values
    /// (`safe_parameter_values_equal` has no port here).
    pub(crate) fn equal_t_satisfied(&self, d: Id<DNode>) -> bool {
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        if self.d_nodes[d].app_equal_t.is_some() {
            for t in [g1, g2] {
                if !self.g_nodes[t].t_node.as_deref().is_some_and(|x| x.value_set) {
                    value_node_stop(
                        "slot 197 (initialise_after_constraints) of a t node in DCM2_application_equal_t_node::satisfied",
                        0xaf_7510,
                    );
                }
            }
            return self.t_value_equal_to(g1, g2);
        }
        let value = self.equal_t_end_value(g2);
        if self.g_nodes[g1].t_node.is_some() {
            return self.t_value_equal_to_value(g1, value);
        }
        value_node_stop(
            "DCM2_geometry::safe_parameter_values_equal of two t values in the satisfied test of EQUAL_T",
            0x40_f150,
        );
    }

    /// `DCM2_scalar_value_g_node::initialise_value(a1)` (slot 367, 0x952e10) of the scalar value `v`. O(b) in the bonds
    /// of `v`, plus the caches of [`Self::value_update_caches`].
    ///
    /// For a free node (+140 more than 1): the mean of slot 375 (`value_from`, [`Self::value_from`]) of each bond, from
    /// the head of the bond list (all the bonds, `DCM2_node_list::node_count` of the list). The sum starts at 0.0 and
    /// adds each value in the sequence of the list. The dimension type 73 (`TANGENT_DIRECTION`) maps each value x
    /// after the first value x₀ to `DCM2_map_into_range(x − x₀, −π, π) + x₀` (0x5c9470) before the sum, and the mean
    /// to `DCM2_map_into_range(mean, −π, π)`. A node with no bond gets 0.0. Then with `a1` slot 377 (`set_value`), else
    /// slot 376 (`set_start_value`). Then `update_caches` (0xb7b2b0).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::value_from`] and [`Self::value_update_caches`].
    pub(crate) fn scalar_value_initialise_value(&mut self, v: Id<GNode>, a1: bool) {
        use std::f64::consts::PI;
        if self.value_node(v).is_some_and(|data| data.kind == ValueKind::Vector) {
            // Slot 367 of a vector value is its own function (0xb80820).
            self.vector_value_initialise_value(v, a1);
            return;
        }
        if self.g_nodes[v].fixed.0 > 1 {
            let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[v].bonds);
            let angle = self.value_node(v).expect("a value g node has its data").dimension_type
                == ConstraintKind::TANGENT_DIRECTION;
            let mut sum = 0.0;
            let mut first = None;
            for &h in &bonds {
                let mut x = self.value_from(v, h).0;
                if angle && let Some(x0) = first {
                    x = super::patterns::map_into_range(x - x0, -PI, PI) + x0;
                }
                sum += x;
                first.get_or_insert(x);
            }
            let mut mean = 0.0;
            if !bonds.is_empty() {
                // `cvtsi2sd` of the count, then `divsd`.
                #[allow(clippy::cast_precision_loss)]
                let n = bonds.len() as f64;
                mean = sum / n;
                if angle {
                    mean = super::patterns::map_into_range(mean, -PI, PI);
                }
            }
            if a1 {
                self.scalar_value_set_value(v, mean);
            } else {
                self.scalar_value_set_start_value(v, mean);
            }
        }
        self.value_update_caches(v);
    }

    /// `DCM2_value_g_node::update_caches()` (0xb7b2b0) of the value `v`: for each bond from the head of the bond list,
    /// slot 125 of its d node (`set_satisfied_and_exciting_caches`), and, if the node at the other end is a t node,
    /// `DCM2_t_node::update_caches` (0xaff030): slot 125 of the three star d nodes of its t star (+536, the star d
    /// nodes +528, +536, and +544), if it has one. O(b), plus the satisfied tests.
    ///
    /// # Panics
    ///
    /// For the panics of the satisfied tests.
    pub(crate) fn value_update_caches(&mut self, v: Id<GNode>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[v].bonds) {
            let d = self.bonds[h].d_node;
            self.d_set_satisfied_and_exciting_caches(d);
            let other = self.other_node(h);
            let star = self.g_nodes[other].t_node.as_deref().and_then(|t| t.star);
            if let Some(star) = star {
                for x in self.star_d_nodes(star) {
                    self.d_set_satisfied_and_exciting_caches(x);
                }
            }
        }
    }

    /// The g node constructor of a value g node (0x5e4ee0 from 0xb7b1f0) with the data `data`, at the head of the
    /// unknown list (+56) of the partition `p`. O(1).
    ///
    /// The `DCM2_scalar_freedom(null, g2, globals, 1, 13)` (0x59a3b0) writes +32 = 0: the geometry is internal. The node
    /// has 1 freedom and the fixed state 2 (free), as each node of the g node constructor with these arguments. The
    /// identity class (+144) and the concentric class (+152) are 0 from the constructor of the base.
    pub(super) fn new_value_g_node(&mut self, p: Id<Partition>, data: ValueNodeData) -> Id<GNode> {
        // A vector value has a `DCM2_vec_2d_freedom` (0x59ab60) of the type 14 as its geometry.
        let kind = if data.kind == ValueKind::Vector {
            GeometryKind::VECTOR
        } else {
            GeometryKind::NUMBER
        };
        let mut geometry = Geometry::new(kind, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let v = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, v, Some(unknown), None);
        self.g_nodes[v].freedoms = 1;
        self.g_nodes[v].value_node = Some(Box::new(data));
        v
    }

    /// `DCM2_scalar_value_g_node::initialise()` (slot 194, 0x952a30) of the scalar value `v` in the partition `p`. O(b)
    /// in the bonds, plus the caches.
    ///
    /// 1. Slot 376 (`set_start_value`) with the fixed value (+536).
    /// 2. `DCM2_value_g_node::initialise` (0xb7b340): slot 367 (`initialise_value(false)`,
    ///    [`Self::scalar_value_initialise_value`]), then the base `DCM2_g_node::initialise` (0x5fa9b0), which makes the
    ///    type classes of the node with `modify_type_classes` (as [`Self::initialise_t_node`] does).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::scalar_value_initialise_value`].
    pub(crate) fn initialise_value_g_node(&mut self, p: Id<Partition>, v: Id<GNode>) {
        let data = self.value_node(v).expect("a value g node has its data");
        if data.kind == ValueKind::Vector {
            self.vector_value_initialise(p, v);
            return;
        }
        let fixed = data.fixed_value;
        self.scalar_value_set_start_value(v, fixed);
        self.scalar_value_initialise_value(v, false);
        if self.modify_type_classes(p) {
            let tt = self.active_tt(p);
            self.create_new_type_classes_of_node(p, v, tt);
        }
        self.initialise_base_g_node(p, v);
    }

    /// `DCM2_vec_2d_value_g_node::initialise()` (slot 194, 0xb80790) of the vector value `v` in the partition `p`.
    /// O(b) in the bonds, plus the caches.
    ///
    /// 1. With the byte +552 clear (always in the port): the start vector of the freedom (+56) becomes the fixed vector
    ///    (+536), then `DCM2_vec_2d_freedom::set_value(+536, false)` in the present apply state.
    /// 2. `DCM2_value_g_node::initialise` (0xb7b340): slot 367 (`initialise_value(false)`,
    ///    [`Self::vector_value_initialise_value`]), then the base `DCM2_g_node::initialise` (0x5fa9b0).
    /// 3. The vector +568 becomes (0, 0).
    ///
    /// Measured with `gdb` in the feat session of the seed 12: the first slot 367 has no bond and keeps (0, 0).
    ///
    /// # Panics
    ///
    /// With `modify_type_classes`: the type class data of a vector value (`verify_g_type_class_data`, 0x615aa0, the
    /// vtable 0xd96278) has no port. For the panics of [`Self::vector_value_initialise_value`].
    fn vector_value_initialise(&mut self, p: Id<Partition>, v: Id<GNode>) {
        let state = self.globals.apply_state;
        let data = self.value_data_mut(v);
        let fixed = data.fixed_vector;
        data.vector.start = [fixed.x, fixed.y];
        data.vector.set_value(state, fixed);
        self.vector_value_initialise_value(v, false);
        assert!(
            !self.modify_type_classes(p),
            "the type class data of a DCM2_vec_2d_value_g_node (verify_g_type_class_data, 0x615aa0) has no port \
             (task {TASK})"
        );
        self.initialise_base_g_node(p, v);
        self.value_data_mut(v).vector_offset = Vec2::ZERO;
    }

    /// `DCM2_vec_2d_value_g_node::initialise_value(a1)` (slot 367, 0xb80820) of the vector value `v`. O(b) in the bonds
    /// of `v`, plus the caches of [`Self::value_update_caches`].
    ///
    /// For a free node (`DCM2_g_node::free`, +140 more than 1 as an unsigned value): the mean of
    /// `derivative_vec_2d` ([`Self::derivative_vec_2d`]) of the t node of the ted star of each bond (slot 223 of its d
    /// node, `ted_star_d_node`), from the head of the bond list (all the bonds, `DCM2_node_list::node_count`). The sum
    /// starts at (0, 0) and adds each vector in the sequence of the list (`D3U_vec2::operator+=`), and the mean is
    /// `D3U_vec2::operator/(n)` (0xb5f130: each component divided by n). A node with no bond gets (0, 0). Then with
    /// `a1` `DCM2_vec_2d_freedom::set_value(mean, false)`, else the start vector (+56) becomes the mean. Then
    /// `update_caches` (0xb7b2b0).
    ///
    /// Measured with `gdb` in the feat session of the seed 12: the two derivatives of the type 77 give the start vector
    /// (0x4005e353f7ceda00, 0x40396147ae147ad4).
    ///
    /// # Panics
    ///
    /// For a bond whose d node is not a ted star d node (the original reads the star of a null node), and for the
    /// panics of the derivatives and of [`Self::value_update_caches`].
    pub(crate) fn vector_value_initialise_value(&mut self, v: Id<GNode>, a1: bool) {
        if !matches!(self.g_nodes[v].fixed.0, 0 | 1) {
            let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[v].bonds);
            let mut sum = Vec2::ZERO;
            for &h in &bonds {
                let x = self.bonds[h].d_node;
                let star = self
                    .ted_star_of(x)
                    .expect("DCM2_ted_star_d_node::ted_star (slot 223) of a bond of a vector value");
                let t = self.gact_node(star);
                sum = sum + self.derivative_vec_2d(t, x);
            }
            let mut mean = Vec2::ZERO;
            if !bonds.is_empty() {
                // `cvtsi2sd` of the count, then `divpd` of the two components.
                #[allow(clippy::cast_precision_loss)]
                let n = bonds.len() as f64;
                mean = Vec2::new(sum.x / n, sum.y / n);
            }
            if a1 {
                self.vector_value_set_value(v, mean);
            } else {
                self.value_data_mut(v).vector.start = [mean.x, mean.y];
            }
        }
        self.value_update_caches(v);
    }

    /// `DCM2_t_node::make_t_value_g_node()` (0xb044f0) of the t node `t`. O(1).
    ///
    /// The constructor `DCM2_t_value_g_node(global data, globals, g2, parametric, unknown_list)` (0xb2ffe0) of the
    /// partition of `t` (slot 28) with the curve of `t` (slot 377, [`Self::t_parametric`]), at the head of the unknown
    /// list ([`Self::new_value_g_node`]). Then `DCM2_scalar_value_g_node::initialise` (0x952a30, called directly,
    /// [`Self::initialise_value_g_node`]) and the identity class (+144) of the counter +2508 of the partition after
    /// its increment.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::initialise_value_g_node`].
    fn make_t_value_g_node(&mut self, t: Id<GNode>) -> Id<GNode> {
        let p = self.partition_of(t);
        let curve = self.t_parametric(t);
        let data = ValueNodeData::new(ValueKind::T, ConstraintKind::T_VALUE, curve);
        let v = self.new_value_g_node(p, data);
        self.initialise_value_g_node(p, v);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        self.g_nodes[v].identity_class = plan.identity_count;
        v
    }

    /// `DCM2_t_node::my_t_value_h()` (0xb00cf0) of the t node `t`: the bond whose other end is the t value of `t`, or
    /// `None`. O(m·b) for m members of the class and b bonds.
    ///
    /// With a type class of `t` (0xb39120): for each member of the class from the head, each bond of the member from
    /// the head (all the bonds) whose other end is a t value (slot 287) with the same class of its curve (+568) as
    /// the class of the curve of `t` (slot 377). Else each bond of `t` from the head whose other end is a t value.
    #[must_use]
    pub fn my_t_value_h(&self, t: Id<GNode>) -> Option<Id<Bond>> {
        let bonds_of = |g: Id<GNode>| nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        let Some(class) = self.own_type_class(t) else {
            return bonds_of(t)
                .into_iter()
                .find(|&h| self.t_value_g_node(self.other_node(h)).is_some());
        };
        let curve_class = |g: Option<Id<GNode>>| g.and_then(|g| self.own_type_class(g));
        let own = curve_class(self.t_parametric(t));
        for &m in &self.type_classes.class(class).members {
            for h in bonds_of(m) {
                if let Some(v) = self.t_value_g_node(self.other_node(h))
                    && own == curve_class(self.value_node(v).and_then(|x| x.curve))
                {
                    return Some(h);
                }
            }
        }
        None
    }

    /// `DCM2_t_node::my_t_value()` (0xb00e00) of the t node `t`: the t value at the other end of
    /// [`Self::my_t_value_h`], or `None`. O(m·b).
    #[must_use]
    pub fn my_t_value(&self, t: Id<GNode>) -> Option<Id<GNode>> {
        self.my_t_value_h(t)
            .and_then(|h| self.t_value_g_node(self.other_node(h)))
    }

    /// `DCM2_t_node::verify_t_value_g_node(class, stack)` (0xb04590) of the t node `t`: the t value of `t`, which the
    /// function makes if it does not exist. O(m·b) for m members and b bonds.
    ///
    /// 1. A t value at the other end of [`Self::my_t_value_h`] is the result.
    /// 2. Else, with the class `class`: the first member of the class from the head whose t value (slot 287) has a
    ///    bond (+168 → +8) and the class of its curve (+568) equal to the class of the curve of `t` (slot 377).
    /// 3. Else a new t value ([`Self::make_t_value_g_node`]), and slot 376 (`set_start_value`) of it with slot 382 of
    ///    `t` (`DCM2_t_node::value`, 0xafde80: the value of its scalar freedom in the present apply state).
    /// 4. After step 2 or 3: `make_equal_to` ([`Self::make_equal_to`]) joins `t` to the value.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::make_t_value_g_node`] and of [`Self::make_equal_to`].
    pub(crate) fn verify_t_value_g_node(
        &mut self,
        t: Id<GNode>,
        class: Option<Id<TypeClass>>,
        stack: Option<&mut Vec<Id<DNode>>>,
    ) -> Id<GNode> {
        if let Some(v) = self.my_t_value(t) {
            return v;
        }
        let curve_class = |s: &Self, g: Option<Id<GNode>>| g.and_then(|g| s.own_type_class(g));
        let found = class.and_then(|class| {
            let own = curve_class(self, self.t_parametric(t));
            self.type_classes.class(class).members.iter().find_map(|&m| {
                let v = self.t_value_g_node(m)?;
                let bonded = !self.bond_lists[self.g_nodes[v].bonds].is_empty();
                let same = own == curve_class(self, self.value_node(v).and_then(|x| x.curve));
                (bonded && same).then_some(v)
            })
        });
        let v = found.unwrap_or_else(|| {
            let v = self.make_t_value_g_node(t);
            let data = self.g_nodes[t].t_node.as_deref().expect("a t node has its data");
            let value = scalar_freedom::value(data.start, &data.transforms, self.globals.apply_state);
            self.scalar_value_set_start_value(v, value);
            v
        });
        self.make_equal_to(t, v, stack);
        v
    }

    /// `DCM2_t_node::make_equal_to(v, stack)` (0xb00aa0) of the t node `t` and its t value `v`: the `EQUAL_T` d node
    /// between them. O(b) in the bonds of `v`, plus the caches.
    ///
    /// 1. With a type class of `t`: `DCM2_type_class::process_frozen_t` (0xb2f760, [`Self::process_frozen_t`]) of the
    ///    class of `t` and the class of `v`.
    /// 2. The d node constructor (0x405390) with `t` first and `v` second, at the head of the system dimension list
    ///    (+144) of the partition of `t`, and a `DCM2_dimension(EQUAL_T, 0.0, NON_RIGID)` with its
    ///    `DCM2_dimension_data(globals, null, dimension, EQUAL_T, null, null, 0)` (set_dimension_data).
    /// 3. Slot 39 (`just_constructed`) and slot 51 (`initialise(0, 1, 0)`) of the d node. With a2 = 1, the base
    ///    initialise (0x414740) calls slot 210 (`update_type_classes(true, true)`, 0x2802a0,
    ///    [`Self::update_type_classes_of_new_d`]): the EQUAL_T (the component 0x40000) puts `t` and `v` into one scalar
    ///    class.
    /// 4. With a stack, the d node goes onto it (the push of 0x600e80: the top is the last item of the port).
    /// 5. Slot 367 of `v` (`initialise_value(false)`, [`Self::scalar_value_initialise_value`]).
    ///
    /// Finding of task C.1pr: with no slot 210, the classes of two llt nodes stay apart after
    /// `make_equal_t_value`, thus `imply_from_fixed_t` (0xb09210) finds the same pair again in each pass, and
    /// `DCM2_make_t_node_implications` (0xb0fb60) does not end. `gdb` measured the feat session of the seed 31: the
    /// original calls `make_equal_t_value` 30 times in the session, and the port without slot 210 calls it more than
    /// 38000 times in one call of the implications.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::process_frozen_t`], of the class update, and of
    /// [`Self::scalar_value_initialise_value`].
    pub(crate) fn make_equal_to(
        &mut self,
        t: Id<GNode>,
        v: Id<GNode>,
        stack: Option<&mut Vec<Id<DNode>>>,
    ) -> Id<DNode> {
        if let Some(class) = self.own_type_class(t) {
            let other = self
                .own_type_class(v)
                .expect("DCM2_type_class::process_frozen_t (0xb2f760) of a t value with a type class");
            self.process_frozen_t(class, other);
        }
        let p = self.partition_of(t);
        let list = self.partitions[p].system_dimensions;
        let d = self.construct_internal_d_node(t, v, ConstraintKind::EQUAL_T, list, Some(0.0));
        self.d_nodes[d].data = DimensionData::new(ConstraintKind::EQUAL_T, false, 0.0, 0, Some(0.0), None);
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.update_type_classes_of_new_d(p, d);
        if let Some(stack) = stack {
            stack.push(d);
        }
        self.scalar_value_initialise_value(v, false);
        d
    }

    /// `DCM2_type_class::process_frozen_t(a1)` (0xb2f760) of the class `this` of a t node and the class `a1` of its t
    /// value. O(1), plus the freeze.
    ///
    /// The first members (the list +80 → +56) of the two classes are X and Y. The curve of X (slot 294,
    /// `t_parametric`) acts only if it is a spline whose `effective_parameterisation` (0x9986e0) is 2, 3, or 4. Then a
    /// frozen X (+140 is 1) with a fixed Y (+140 is 0) gets slot 91 (`freeze(false)`), and a fixed X with a frozen Y
    /// gives Y the same slot.
    ///
    /// # Panics
    ///
    /// For the freeze of a member (slot 91 of a t node or of a t value has no port here).
    fn process_frozen_t(&self, this: Id<TypeClass>, a1: Id<TypeClass>) {
        let first = |c: Id<TypeClass>| {
            *self
                .type_classes
                .class(c)
                .members
                .first()
                .expect("a type class has its first member")
        };
        let (x, y) = (first(this), first(a1));
        let curve = self.g_nodes[x]
            .t_node
            .as_deref()
            .map_or_else(|| self.value_node(x).and_then(|v| v.curve), |_| self.t_parametric(x));
        let Some(curve) = curve else {
            return;
        };
        if self.geometry(curve).spline.is_none() {
            return;
        }
        let spline = self.spline(curve);
        let fixed = self.g_nodes[curve].fixed.0 == 0 || self.in_rigid_set(curve);
        let parameterisation = if spline.rigidity == 0 || fixed {
            0
        } else {
            spline.parameterisation
        };
        if !(2..=4).contains(&parameterisation) {
            return;
        }
        let (sx, sy) = (self.g_nodes[x].fixed.0, self.g_nodes[y].fixed.0);
        if (sx == 1 && sy == 0) || (sx == 0 && sy == 1) {
            value_node_stop("slot 91 (freeze) of DCM2_type_class::process_frozen_t", 0xb2_f760);
        }
    }

    /// `DCM2_t_node::make_equal_t_value(a1, stack)` (0xb04690) of the t nodes `t` and `a1`: one t value for the two, or
    /// an `EQUAL_T` d node between their two t values. The result is the new or the found d node, or `None`. O(m·b)
    /// for m members of the classes and b bonds.
    ///
    /// 1. V = `verify_t_value_g_node(t, class of a1, stack)` and W = `verify_t_value_g_node(a1, class of t, stack)`
    ///    ([`Self::verify_t_value_g_node`]). V = W gives `None`.
    /// 2. With a type class of `t`: the classes of V and W differ, neither includes a contradiction, and the curves of
    ///    the two t nodes (slot 377) have the same class: slot 369 of V with W (`make_equal`, [`Self::value_make_equal`]),
    ///    and `None`. Curves of different classes go to step 4. Each other case gives `None`.
    /// 3. With no type class of `t`: for the same curve, slot 369 of V with W, and the d node of [`Self::my_t_value_h`]
    ///    of `t` (+56). For two curves, step 4.
    /// 4. The d node constructor (0x405980) with a `DCM2_dimension(EQUAL_T, 0.0, NON_RIGID)` between V and W, at the
    ///    head of the system dimension list (+144) of the partition of `t`, then slot 39 (`just_constructed`) and slot
    ///    51 (`initialise(0, 1, 0)`, with slot 210 for a2 = 1, refer to [`Self::make_equal_to`]). With a stack, the d
    ///    node goes onto it.
    ///
    /// # Panics
    ///
    /// For the panics of the called functions.
    pub(crate) fn make_equal_t_value(
        &mut self,
        t: Id<GNode>,
        a1: Id<GNode>,
        mut stack: Option<&mut Vec<Id<DNode>>>,
    ) -> Option<Id<DNode>> {
        let class_of_a1 = self.own_type_class(a1);
        let v6 = self.verify_t_value_g_node(t, class_of_a1, stack.as_deref_mut());
        let class_of_t = self.own_type_class(t);
        let v9 = self.verify_t_value_g_node(a1, class_of_t, stack.as_deref_mut());
        if v6 == v9 {
            return None;
        }
        let curve_class = |s: &Self, g: Id<GNode>| s.t_parametric(g).and_then(|c| s.own_type_class(c));
        if class_of_t.is_some() {
            let (c6, c9) = (self.own_type_class(v6), self.own_type_class(v9));
            let contradicted =
                |c: Option<Id<TypeClass>>| c.is_some_and(|c| self.type_classes.class(c).includes_contradiction());
            if c6 == c9 || contradicted(c6) || contradicted(c9) {
                return None;
            }
            if curve_class(self, t) == curve_class(self, a1) {
                self.value_make_equal(v6, v9);
                return None;
            }
        } else if self.t_parametric(t) == self.t_parametric(a1) {
            self.value_make_equal(v6, v9);
            return self.my_t_value_h(t).map(|h| self.bonds[h].d_node);
        }
        let p = self.partition_of(t);
        let list = self.partitions[p].system_dimensions;
        let d = self.construct_internal_d_node(v6, v9, ConstraintKind::EQUAL_T, list, Some(0.0));
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.update_type_classes_of_new_d(p, d);
        if let Some(stack) = stack {
            stack.push(d);
        }
        Some(d)
    }

    /// Slot 369 (`make_equal(a1)`) of the value `this`: the value `a1` gives its bonds to `this`. O(b) in the bonds of
    /// `a1`, plus the caches.
    ///
    /// `DCM2_t_value_g_node::make_equal` (0xb2fa40) first: two different classes (0xb39120) of the two nodes give slot
    /// 35 of the class of `this` (`include`, [`Self::include_type_class`]) with the class of `a1`. Then
    /// `DCM2_value_g_node::make_equal` (0xb7a690):
    ///
    /// 1. For the tt 0 and then 1: the class of `this` for its component (`g_comp`, the scalar class) in that tt, if it
    ///    exists and differs from the class of `a1`, includes the class of `a1` (slot 35).
    /// 2. While `a1` has a bond, its head H: a d node of H whose other end is `this` gets slot 21 (`erase`, the d node
    ///    and its two bonds). Else H goes to `this` (`DCM2_h_node::move_to_g_node`, 0x61e3a0,
    ///    [`Self::move_bond_to_g_node`]). The references of the d node (+256, +264) follow, which the port derives from
    ///    the bonds. The bond item of H in the tt 0 and 1 (`tc_h_node`) gets the class of `this` (+72).
    /// 3. Slot 367 of `this` (`initialise_value(false)`, [`Self::scalar_value_initialise_value`]).
    ///
    /// # Panics
    ///
    /// For a bond item of a moved bond (its class has no port here), and for the panics of the include and of
    /// [`Self::scalar_value_initialise_value`].
    pub(crate) fn value_make_equal(&mut self, this: Id<GNode>, a1: Id<GNode>) {
        let p = self.partition_of(this);
        if self.value_node(this).is_some_and(|v| v.kind == ValueKind::T) {
            let (c1, c2) = (self.own_type_class(this), self.own_type_class(a1));
            if c1 != c2 {
                let (Some(c1), Some(c2)) = (c1, c2) else {
                    value_node_stop(
                        "slot 35 (include) of a null type class in DCM2_t_value_g_node::make_equal",
                        0xb2_fa40,
                    );
                };
                if let Err(reason) = self.include_type_class(c1, c2) {
                    let tt = self.active_tt(p);
                    self.mark_type_classes_unported(p, tt, reason);
                }
            }
        }
        for tt in [0, 1] {
            let c1 = self.type_classes.type_class_unchecked(this, GComp::SCALAR, tt);
            let c2 = self.type_classes.type_class_unchecked(a1, GComp::SCALAR, tt);
            if let Some(c1) = c1
                && c2 != Some(c1)
            {
                let Some(c2) = c2 else {
                    value_node_stop(
                        "slot 35 (include) of a null type class in DCM2_value_g_node::make_equal",
                        0xb7_a690,
                    );
                };
                if let Err(reason) = self.include_type_class(c1, c2) {
                    self.mark_type_classes_unported(p, tt, reason);
                }
            }
        }
        while let Some(h) = self.bond_lists[self.g_nodes[a1].bonds].head() {
            let d = self.bonds[h].d_node;
            if self.other_node(h) == this {
                self.erase_between_fixed(d);
                continue;
            }
            self.move_bond_to_g_node(h, this);
            for tt in [0, 1] {
                // The include of step 1 moved the item into the class of `this` (`include_base` writes the class of
                // each item), thus the write of +72 keeps the class that the port has.
                if let Some(&item) = self.type_classes.bond_items.get(&(h, tt)) {
                    let class = self.type_classes.type_class_unchecked(this, GComp::SCALAR, tt);
                    assert!(
                        class == Some(self.type_classes.items[item].class),
                        "the bond item of a moved bond with a class that is not the class of the value in \
                         DCM2_value_g_node::make_equal (0xb7a690) comes with task {TASK}"
                    );
                }
            }
        }
        self.scalar_value_initialise_value(this, false);
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::ValueKind;
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// The ellipse 1 with the points 2 and 3, the coincidents 11 and 12 of the points on the ellipse (the help
    /// parameters 0.2 and 1.1), and the t parameter nodes 21 and 22 of the two coincidents, with the t nodes of the
    /// backdoor. The two t nodes get the values 0.2 and 1.1.
    fn two_t_nodes() -> (System<TestApp>, Id<GNode>, [Id<GNode>; 2]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        s.app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        s.app.shapes.insert(3, Shape::Point([1.4, 1.8]));
        for (d, value) in [(11, 0.2), (12, 1.1)] {
            s.app.dimensions.insert(d, (DType::Coincident, 0.0));
            s.app.help_parameters.borrow_mut().insert((d, 1), value);
        }
        let g = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        s.globals.backdoor.create_t_nodes = true;
        let points = [2, 3].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a point"));
        let t = [(11, points[0], 21, 0.2), (12, points[1], 22, 1.1)].map(|(ad, point, pn, value)| {
            let d = s.add_d(AppPtr::from_addr(ad), point, g).expect("a coincident");
            let t = s.t_parameter_node(AppPtr::from_addr(pn), g, d).expect("a t node");
            s.g_nodes[t].t_node.as_deref_mut().expect("a t node").start = value;
            t
        });
        (s, g, t)
    }

    #[test]
    fn two_t_nodes_on_one_curve_share_one_t_value_with_the_mean_of_their_values() {
        let (mut s, g, [t1, t2]) = two_t_nodes();
        let d = s
            .make_equal_t_value(t1, t2, None)
            .expect("the EQUAL_T d node of the first t node");
        let v = s.my_t_value(t1).expect("a t value");
        assert_eq!(s.my_t_value(t2), Some(v), "one t value for the two t nodes");
        let data = s.value_node(v).expect("the data of the value");
        assert_eq!(
            (data.kind, data.dimension_type, data.curve),
            (ValueKind::T, ConstraintKind::T_VALUE, Some(g))
        );
        // The bond of the second t node moved to the head of the bond list of the value: the sum starts with 1.1.
        let mean: f64 = ((0.0 + 1.1) + 0.2) / 2.0;
        assert_eq!(s.scalar_value_of(v).to_bits(), mean.to_bits());
        let p = s.partition_of(t1);
        let values: Vec<Id<GNode>> = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)
            .into_iter()
            .filter(|&x| s.value_node(x).is_some())
            .collect();
        assert_eq!(values.len(), 2, "the second value stays in the unknown list");
        let empty = values.into_iter().find(|&x| x != v).expect("the second value");
        assert!(
            s.bond_lists[s.g_nodes[empty].bonds].is_empty(),
            "the merge took its bond"
        );
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(system.len(), 2);
        assert!(system.iter().all(|&x| s.d_nodes[x].kind == ConstraintKind::EQUAL_T));
        assert_eq!(s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node), [t1, v]);
        assert!(
            !s.equal_t_satisfied(d),
            "the t node at 0.2 is not at the mean of the value"
        );
        s.g_nodes[t1].t_node.as_deref_mut().expect("a t node").start = mean;
        assert!(s.equal_t_satisfied(d), "the t node at the mean of the value");
    }

    #[test]
    fn a_t_value_is_the_slot_287_of_its_own_node_only() {
        let (mut s, _, [t1, _]) = two_t_nodes();
        let v = s.verify_t_value_g_node(t1, None, None);
        assert_eq!(s.t_value_g_node(v), Some(v));
        assert_eq!(s.t_value_g_node(t1), None);
        assert_eq!(
            s.verify_t_value_g_node(t1, None, None),
            v,
            "the second call finds the same value"
        );
        assert_eq!(s.scalar_value_of(v).to_bits(), 0.2_f64.to_bits());
        assert_eq!(s.g_nodes[v].fixed.0, 2, "a free node");
    }
}
