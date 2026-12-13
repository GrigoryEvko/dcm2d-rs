//! The t equal derivatives (task N02): the activate of a `DCM2_t_equal_derivative_d_node`, its scalar value g node,
//! its ted stars, and its ted d nodes.
//!
//! # The class family of the original
//!
//! With t nodes, an equal derivative of `add_d` (the types 19 thru 22 and 36) is a `DCM2_t_equal_derivative_d_node`
//! (0x158 bytes, vtable 0xe263c0, a `DCM2_t_d_node`) between two ends: the llt node of a curve that is an alias
//! parametric (an ellipse, a spline, a parametric curve, or a conic), or the geometry itself (a line or a circle).
//! Refer to `make_t_equal_derivative_d_node` (0xaf4fc0, 0xaf5140) in the submodule `create`. The family has about
//! 125 functions (25800 bytes without the export and the import); the groups and their entry points:
//!
//! - The d node (`DCM2_t_equal_derivative_d_node`, 28 own slots): `activate` (slot 52, 0xaf70b0, 1029 bytes),
//!   `make_value_g_node` (0xaf53a0, 387), `make_ted_star` (0xaf5530, 403), `construct_ted_star` (0xaf56d0, 24),
//!   `set_alignment` (slot 258, 0xaf59a0, 74), `current_alignment` (0xaf56f0, 678), `satisfied` (slot 107, 0xaf4b10,
//!   962), `model_satisfied` (slot 259, 0xaf68c0, 1098), `one_analytic_model_satisfied` (0xaf5d40, 476),
//!   `set_as_between_fixed` (0xaf5f20, 330), `get_help_parameters` (slot 192, 0xaf4870, 665),
//!   `compute_output_status` (slot 42, 0xaf4ee0, 224), `constraint_solvability_state` (slot 276, 0xaf4510, 181),
//!   `application_between_rigid` (slot 146, 0xaf47c0, 167), `find_value_g` (0xaf59f0, 160), `originating` (slot 72,
//!   0xaf4480, 15), and the empty `update_type_classes` (slot 210, 0xaf74e0) and `update_help_points` (slot 194,
//!   0xaf4490).
//! - The value: `DCM2_scalar_value_g_node` (0x238 bytes, vtable 0xe155c8) for the types 19 (the value type 73,
//!   `TANGENT_DIRECTION`) and 36 (the value type 80, `T_CURVATURE_DERIVATIVE`), `DCM2_curvature_value_g_node` (0x2d0
//!   bytes, vtable 0xda9858) for the type 20, and `DCM2_vec_2d_value_g_node` (0x248 bytes, vtable 0xe30a88) for the
//!   types 21 (`TANGENT_VEC`) and 22 (`TANGENT_VEC_DERIVATIVE`). Refer to [`super::super::value_nodes`].
//! - The ted star (`DCM2_ted_star`, 0x240 bytes, vtable 0xe257e8, a `DCM2_star_node`, constructors 0xaf4140 and
//!   0xaf4180): +552 the t equal derivative d node (`ext`, 0xaf40b0), +560 the aligned byte (`set_aligned`, 0xaf4240),
//!   +568 the ic node of `DCM2_ic_node::make_ted_star` (0x6212e0). Its own slots: `originating` (0xaf40c0),
//!   `satisfied` (0xaf4250, 417), `t_radius_of_curvature` (0xaf6230), `t_curvature` (0xaf62e0),
//!   `t_curvature_derivative` (0xaf6500), and the accessors `my_t_node` (0xaf41d0), `my_parametric` (0xaf4210), and
//!   `my_value_g_node` (0xaf41f0).
//! - The ted star d node (`DCM2_ted_star_d_node`, 0x138 bytes, vtable 0xe24d58, a `DCM2_star_d_node`, constructor
//!   0xaf3f20) with 20 own slots: `satisfied` (0xaf3a00), `measured_value` (0xaf39d0), `required_value` (0xaf4040),
//!   `update_type_classes` (0xaf3ce0), `move_supports` (0xaf3a70), `load_into_bond` (0xaf3b50), `add_to_box`
//!   (0xaf3f70), `g_comp_satisfied` (0xaf3a40), and `allocate_foa_data` (0x53f570).
//! - The ted d node (`DCM2_ted_d_node`, 0x148 bytes, vtable 0xe242d0, a `DCM2_d_node`, constructor 0xaf3870): +312
//!   the aligned byte, +320 the t equal derivative d node. Its own slots: `satisfied` (0xaf35c0), `effective_value`
//!   (0xaf3590), `load_into_bond` (0xaf36f0), `ted_aligned` (0xaf3960), and `allocate_foa_data` (0x53f510).
//! - The derivatives: `DCM2_g_node::derivative_scalar` (0xaf6590 for a ted d node, 0xaf6680 for a ted star d node),
//!   `derivative_vec_2d` (0xaf67f0), and the slots 348 thru 354 of the t node and of the g node (`tangent_direction`,
//!   0xaf60d0 and 0xaf6070, `t_curvature_derivative`, 0xaf4750 and 0xaf64d0).
//! - The numeric rows: `DCM2_ted_row` (vtable 0xe281e0, 0xafc000 and its slots) and `DCM2_ted_star_row` (vtable
//!   0xe284a0, 0xafc060 and its slots), and the first-order data `DCM2_foa_ted_d_node_data` (0x50c780) and
//!   `DCM2_foa_ted_star_d_node_data` (0x50c670).
//!
//! # The activate
//!
//! `initialise` of a t equal derivative d node calls `activate` in each solve. The activate makes the value g node,
//! and joins each end to it: an end with a t node (slot 279) gets a ted star of three star d nodes on the t node, on
//! its curve, and on the value, and an end with no t node gets a ted d node between the geometry and the value. Thus
//! the two ends have the same derivative through the value. The type of the new d nodes is the type of the value
//! (73 or 80 for a scalar value). The activate then prunes the t equal derivative d node with the status 15
//! (`REDUNDANT`), and the clean up of the solve erases the value, the stars, and the d nodes.
//!
//! # How the port fits them
//!
//! As the t nodes do: the ted star is a star g node of [`StarKind::Ted`] in the arena of the g nodes, with the aligned
//! byte in [`crate::system::star::StarData::aligned`] and the t equal derivative d node as its originating d node.
//! The ted star d nodes are star d nodes of that star. The ted d node is a d node with the optional box
//! [`TedDNodeClass`] ([`DNode::ted`]). The value is a value g node of [`ValueKind::Scalar`]. No parallel graph exists,
//! and each walk of the port that knows the g nodes, the d nodes, and the bonds also walks the ted nodes.
//!
//! # What the port has
//!
//! - The activate (0xaf70b0) with the scalar value, the curvature value (its two freedoms, [`ValueKind::Curvature`]),
//!   the ted stars, and the ted d nodes, and the slot 375 of a scalar value (`value_from`, 0x952ad0) with the two
//!   `derivative_scalar` functions for the value types 73, 75, and 80.
//! - The satisfied tests of the three classes, slot 210 of a ted star d node, slot 42 of the t equal derivative d
//!   node, and the stop tables of the unported slots ([`TED_STAR_D_OVERRIDES`], [`TED_D_OVERRIDES`], and
//!   [`T_EQUAL_DERIVATIVE_D_OVERRIDES`]).
//!
//! The vector values (the types 21 and 22) and the constraint loops of the activate are named stops. The walk of
//! `DCM2_equal_t_occ::imply_from_equal_derivatives` (0xb0efa0) with the value g nodes (`verify`, the collect of the
//! curve joins of the t values, `merge_equal_derivatives`, `imply_equal_t_from_equal_derivatives`, and
//! `imply_equivalences`) is in the submodule `ted_imply`, and the prune rules of the t values of the lines 1793 and
//! 1794 of `prune_overconstrained` are in the submodule `t_value_prune`.

use std::f64::consts::PI;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::star::StarKind;
use crate::system::value_nodes::{ValueKind, ValueNodeData};
use crate::system::{Partition, System};

/// The fields of a `DCM2_ted_d_node` (0x148 bytes, vtable 0xe242d0, constructor 0xaf3870) after the d node base.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct TedDNodeClass {
    /// The t equal derivative d node that made the node (+320, `my_t_equal_derivative_d_node`, 0x362b70)
    pub parent: Id<DNode>,
    /// The byte +312 (`ted_aligned`, 0xaf3960): the constructor writes 1, and the activate of the second end writes
    /// 0 if the alignment of the t equal derivative d node is not 0
    pub aligned: bool,
}

/// The slots of the primary d node vtable (0 to 331) that `DCM2_ted_star_d_node` (0xe24d58) replaces, without the
/// destructors, the accessors, and the ported slots 21 (a thunk to the base erase), 51, 107, and 210: the slot, the
/// function, and its address. The base is the vtable of `DCM2_d_node` (0xdb7590), read with `gdb` on the file.
pub const TED_STAR_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (58, "DCM2_star_d_node::prune", 0x9c_af90),
    (61, "DCM2_star_d_node::free_subgraph", 0x9c_ad50),
    (63, "DCM2_star_d_node::move_dependent", 0x9c_ada0),
    (73, "DCM2_ted_star_d_node::originating_is_system", 0xaf_3e60),
    (85, "DCM2_ted_star_d_node::move_supports", 0xaf_3a70),
    (92, "DCM2_ted_star_d_node::measured_value", 0xaf_39d0),
    (93, "DCM2_star_d_node::measure_dimension", 0x9c_ad40),
    (94, "DCM2_ted_star_d_node::required_value", 0xaf_4040),
    (95, "DCM2_ted_star_d_node::solved_value", 0xaf_39c0),
    (99, "DCM2_star_d_node::numerical_resolve", 0x9c_b290),
    (100, "DCM2_star_d_node::numerical_passify_all_active", 0x9c_b360),
    (101, "DCM2_star_d_node::numerical_move_dependent", 0x6f_05c0),
    (102, "DCM2_star_d_node::numerical_move_supports", 0x9c_b130),
    (119, "DCM2_star_d_node::ok_for_last_chance_subdiag", 0x6f_05b0),
    (132, "DCM2_ted_star_d_node::allocate_foa_data", 0x53_f570),
    (147, "DCM2_star_d_node::between_rigid", 0x9c_bfe0),
    (185, "DCM2_star_d_node::pre_resolve_and_passify", 0x86_1720),
    (206, "DCM2_ted_star_d_node::t_propagate_for_splitting", 0xaf_39e0),
    (263, "DCM2_star_d_node::within_set", 0x9c_ba10),
    (276, "DCM2_star_d_node::constraint_solvability_state", 0x9c_b1e0),
    (298, "DCM2_star_d_node::original_dimension_data", 0x9c_b0d0),
    (326, "DCM2_ted_star_d_node::load_into_bond", 0xaf_3b50),
    (331, "DCM2_ted_star_d_node::add_to_box", 0xaf_3f70),
];

/// The slots of the primary d node vtable that `DCM2_ted_d_node` (0xe242d0) replaces, without the destructors, the
/// accessors, the export, and the ported slot 107. The base is the vtable of `DCM2_d_node` (0xdb7590).
pub const TED_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (132, "DCM2_ted_d_node::allocate_foa_data", 0x53_f510),
    (156, "DCM2_ted_d_node::effective_value", 0xaf_3590),
    (206, "DCM2_ted_d_node::t_propagate_for_splitting", 0xaf_35b0),
    (326, "DCM2_ted_d_node::load_into_bond", 0xaf_36f0),
];

/// The slots of the primary d node vtable that `DCM2_t_equal_derivative_d_node` (0xe263c0) replaces with a function
/// that has no port. The base is the vtable of `DCM2_d_node` (0xdb7590). The slots of `DCM2_t_d_node`, the export,
/// the accessors, the empty slots 194 and 210, and the ported slots 42, 52, 107, and 258 are not in the table.
pub const T_EQUAL_DERIVATIVE_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (
        146,
        "DCM2_t_equal_derivative_d_node::application_between_rigid",
        0xaf_47c0,
    ),
    (192, "DCM2_t_equal_derivative_d_node::get_help_parameters", 0xaf_4870),
    (259, "DCM2_t_equal_derivative_d_node::model_satisfied", 0xaf_68c0),
    (
        276,
        "DCM2_t_equal_derivative_d_node::constraint_solvability_state",
        0xaf_4510,
    ),
];

/// The dimension type of the value of a t equal derivative of the type `kind` (`make_value_g_node`, 0xaf53a0, and
/// `find_value_g`, 0xaf59f0): 73 for 19, 75 for 20, 76 for 21, 77 for 22, and 80 for 36. `None` for each other type.
/// O(1).
#[must_use]
pub const fn value_type_of(kind: ConstraintKind) -> Option<ConstraintKind> {
    match kind.0 {
        19 => Some(ConstraintKind::TANGENT_DIRECTION),
        20 => Some(ConstraintKind::T_CURVATURE),
        21 => Some(ConstraintKind::TANGENT_VEC),
        22 => Some(ConstraintKind::TANGENT_VEC_DERIVATIVE),
        36 => Some(ConstraintKind::T_CURVATURE_DERIVATIVE),
        _ => None,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_t_equal_derivative_d_node::activate(a1)` (slot 52, 0xaf70b0) of the t equal derivative d node `d`. O(b)
    /// in the bonds of the two ends, plus the satisfied caches and the derivatives.
    ///
    /// 1. If the first bond (+120) or its pair (+64) is passive: `DCM2_h_node::activate` (0x61dbf0) of the two.
    /// 2. Slot 258 (`set_alignment(null)`, 0xaf59a0, [`Self::t_equal_derivative_set_alignment`]).
    /// 3. `make_value_g_node(type, system)` (0xaf53a0, [`Self::make_ted_value_g_node`]). With no value (a type that is
    ///    not an equal derivative), the activate ends here.
    /// 4. Slot 194 of the value (`DCM2_scalar_value_g_node::initialise`, 0x952a30, [`Self::initialise_value_g_node`]),
    ///    then the bit 0x10 of the flags of the data (+120): the alignment of the d node is 0.
    /// 5. `collect_constraint_loops(2)` (0x316130). With `true` the original makes a `DCM2_constraint_loop`
    ///    "t_equal_derivative_d_node::activate" with the stars and the d nodes.
    /// 6. The first end, the g node of the first bond: with a t node (slot 279), `make_ted_star` (0xaf5530,
    ///    [`Self::make_ted_star`]) and +552 of the star = `d`. Else a ted d node on the g node
    ///    ([`Self::new_ted_d_node`]).
    /// 7. The second end, the g node of the pair bond: the same, and with no bit 0x10, `set_aligned(false)`
    ///    (0xaf4240) of the star or +312 = 0 of the ted d node.
    /// 8. Slot 367 of the value (`initialise_value(false)`, 0x952e10, [`Self::scalar_value_initialise_value`]): the
    ///    mean of the derivatives of the two ends. A ted d node of the type 80 on a circle at the first end also
    ///    gives slot 336 (`scalar_value`, 0x31f1f0) of the value, which only reads it.
    /// 9. Slot 58 of `d` (`DCM2_d_node::prune(15)`, 0x4145f0, [`Self::prune_d_node`]).
    ///
    /// Measured with `gdb` in the feat sessions of the seeds 2, 36, and 56: two ted stars for each t equal derivative
    /// d node, and no constraint loop and no `DCM2_tc_h_node` (the types tables do not modify) in the activate. The
    /// start value of the value of the type 73 after step 8 (`set_start_value`, 0x952d30) has the bits of the port:
    /// 0xc002dfbaa7602b52 in the seed 36 and 0xc002668679eda290 in the seed 56. The curvature value of the type 75 has
    /// the bits of the port in the seeds 2 (0xbfe092e195a781b6), 194 (0xbfc25005d8799732), and 313
    /// (0xbfd0797f9f2f842a).
    ///
    /// # Panics
    ///
    /// With `collect_constraint_loops(2)`, with the types tables that modify (slot 210 of the new d nodes), for the
    /// types 21 and 22 (the vector values), and for the panics of the callees.
    pub(crate) fn activate_t_equal_derivative(&mut self, d: Id<DNode>) {
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        if self.bonds[h1].passive || self.bonds[h2].passive {
            self.activate_bond(h1);
            self.activate_bond(h2);
        }
        self.t_equal_derivative_set_alignment(d);
        let p = self.partition_of_d(d);
        let list = self.partitions[p].system_dimensions;
        let Some(v) = self.make_ted_value_g_node(p, self.d_nodes[d].kind) else {
            return;
        };
        self.initialise_value_g_node(p, v);
        let aligned = self.d_nodes[d].data.flags & crate::model::dimension::flags::MEASURED_SIDE != 0;
        if self.collect_constraint_loops(p, 2) {
            super::t_node_stop(
                "the DCM2_constraint_loop \"t_equal_derivative_d_node::activate\" of \
                 DCM2_t_equal_derivative_d_node::activate",
                0xaf_70b0,
            );
        }
        if self.modify_type_classes(p) {
            super::t_node_stop(
                "slot 210 (update_type_classes, 0xaf3ce0 and 0x2802a0) of the new ted d nodes and ted star d nodes in \
                 DCM2_t_equal_derivative_d_node::activate",
                0xaf_70b0,
            );
        }
        for (h, second) in [(h1, false), (h2, true)] {
            let g = self.bonds[h].g_node;
            if self.g_nodes[g].t_node.is_some() {
                let star = self.make_ted_star(g, v, d);
                if second && !aligned {
                    self.g_nodes[star].star.as_mut().expect("the star has its data").aligned = false;
                }
            } else {
                let x = self.new_ted_d_node(g, v, d, list);
                if second
                    && !aligned
                    && let Some(class) = self.d_nodes[x].ted.as_mut()
                {
                    class.aligned = false;
                }
            }
        }
        self.scalar_value_initialise_value(v, false);
        let _ = self.prune_d_node(d, NodeStatus::Redundant);
    }

    /// `DCM2_t_equal_derivative_d_node::make_value_g_node(type, system)` (0xaf53a0) in the partition `p`: a new value
    /// g node at the head of the unknown list (+56), or `None` for a type that is not an equal derivative. O(1).
    ///
    /// The types 19 and 36 make a `DCM2_scalar_value_g_node` (constructor 0x953cf0) of the value type 73 or 80
    /// ([`value_type_of`]). The constructor writes +536 = 0.0, +544 = 0, and +552 = +560 = null, and slot 41
    /// (`verify_g_type_class_data`, 0x615a00) makes the type class data, which the port makes when it reads it. The
    /// type 20 makes a `DCM2_curvature_value_g_node` (constructor 0x31eeb0): the scalar value of the type 75 with +568
    /// = 0 and the second scalar freedom (+576, `DCM2_scalar_freedom(null, g2, globals, 1, 13)`). The types 21 and 22
    /// make a `DCM2_vec_2d_value_g_node` (constructor 0xb815a0) of the value type 76 or 77: a new
    /// `DCM2_vec_2d_freedom(null, g2, globals, 1)` (0x59ab60) as its geometry, +536 = (0, 0), +552 = 0, +560 = null,
    /// and +568 = (0, 0).
    pub(crate) fn make_ted_value_g_node(&mut self, p: Id<Partition>, kind: ConstraintKind) -> Option<Id<GNode>> {
        let value_type = value_type_of(kind)?;
        let class = match kind.0 {
            19 | 36 => ValueKind::Scalar,
            20 => ValueKind::Curvature,
            _ => ValueKind::Vector,
        };
        let data = ValueNodeData::new(class, value_type, None);
        Some(self.new_value_g_node(p, data))
    }

    /// `DCM2_t_equal_derivative_d_node::make_ted_star(t, v)` (0xaf5530) of the t node `t` and the value `v`, with
    /// `origin` the t equal derivative d node that the caller writes into +552 (`construct_ted_star`, 0xaf56d0). O(1).
    ///
    /// 1. `DCM2_ted_star(globals, global data, unknown_list)` (0xaf4140) of the partition of `t` (slot 28): a star g
    ///    node of [`StarKind::Ted`] ([`Self::new_star_g_node`]) with +552 = null, +568 = null, and +560 = 1.
    /// 2. Three `DCM2_ted_star_d_node(g, star, type, system_dimension_list)` (0xaf3f20, the star d node constructor
    ///    0x9cbdd0, [`Self::new_star_d_node`]) with the type of the value (+528): on `t`, on the curve of `t` (slot
    ///    377), and on `v`. Then `set_star` (0x9ccec0).
    /// 3. Slot 194 of the star: the base `DCM2_g_node::initialise` (0x5fa9b0, [`Self::initialise_g_node`]).
    /// 4. Slot 39 of each star d node: the base `just_constructed` (0x412f50). Then slot 51 of each:
    ///    `DCM2_star_d_node::initialise(false, true, false)` (0x9cca40, [`Self::initialise_star_d_node`]), which reads
    ///    the rigidity of the first star d node (`originating` gives +528 while +552 is null).
    ///
    /// # Panics
    ///
    /// For a t node with no curve, and for the panics of the callees.
    pub(crate) fn make_ted_star(&mut self, t: Id<GNode>, v: Id<GNode>, origin: Id<DNode>) -> Id<GNode> {
        let p = self.partition_of(t);
        let star = self.new_star_g_node(p, StarKind::Ted, origin);
        let kind = self
            .value_node(v)
            .expect("the value of a ted star is a value g node")
            .dimension_type;
        let curve = self.t_parametric(t).expect("a t node has its curve");
        let list = self.partitions[p].system_dimensions;
        let stars = [t, curve, v].map(|g| self.new_star_d_node(list, kind, g, star));
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = stars.map(Some);
        self.initialise_g_node(p, star);
        for x in stars {
            self.just_constructed(x);
        }
        for x in stars {
            self.initialise_star_d_node(x, true);
        }
        star
    }

    /// `DCM2_ted_d_node(g, v, type, parent, list)` (0xaf3870) with the type of the value `v`, then slot 39 (the base
    /// `just_constructed`, 0x412f50) and slot 51 (the base `DCM2_d_node::initialise(false, a1, false)`, 0x414740) of
    /// the new node. O(1).
    ///
    /// The d node constructor (0x405390) puts the node at the head of `list` with its first bond on `g` and its second
    /// bond on `v`. Then +320 = `parent`, a `DCM2_dimension(type, 0.0, NON_RIGID)` with its
    /// `DCM2_dimension_data(globals, null, dimension, type, G, null, 0)` (G the geometry of `g`: a dim end with no help
    /// point), and +312 = 1.
    ///
    /// # Panics
    ///
    /// For the panics of the initialise.
    pub(crate) fn new_ted_d_node(
        &mut self,
        g: Id<GNode>,
        v: Id<GNode>,
        parent: Id<DNode>,
        list: Id<NodeList<DNode>>,
    ) -> Id<DNode> {
        let kind = self
            .value_node(v)
            .expect("the value of a ted d node is a value g node")
            .dimension_type;
        let x = self.construct_internal_d_node(g, v, kind, list, Some(0.0));
        self.d_nodes[x].data = DimensionData::new(kind, false, 0.0, 0, Some(0.0), None);
        self.d_nodes[x].ted = Some(TedDNodeClass { parent, aligned: true });
        self.just_constructed(x);
        self.initialise_d_node_with(x, Some(false));
        x
    }

    /// `DCM2_scalar_value_g_node::value_from(h, status)` (slot 375, 0x952ad0) of a scalar value with its bond `h`: the
    /// derivative of the end of the d node of `h`. O(p²) in the degree of a spline.
    ///
    /// A star d node (slot 324) gives `derivative_scalar(T, x)` (0xaf6680, [`Self::ted_star_derivative`]) with T the
    /// t node of its ted star (`my_t_node`, 0xaf41d0: slot 279 of `gact_node`) and x the star d node. Each other d
    /// node is a ted d node (slot 238), and gives `derivative_scalar(g, x)` (0xaf6590, [`Self::ted_d_derivative`])
    /// with g the node at the other end of `h`. Slot 380 (`value`) of the value comes first, and only reads it.
    ///
    /// # Panics
    ///
    /// For the panics of the two derivatives.
    pub(crate) fn ted_value_from(&self, h: Id<Bond>) -> f64 {
        let x = self.bonds[h].d_node;
        if let Some(star) = self.star_of_d(x) {
            let t = self.gact_node(star);
            return self.ted_star_derivative(t, x);
        }
        self.ted_d_derivative(self.other_node(h), x)
    }

    /// `DCM2_g_node::derivative_scalar(x)` (0xaf6680) of the t node `t` with the ted star d node `x`. O(p²) in the
    /// degree of a spline.
    ///
    /// With C the curve of the star (`my_parametric`, 0xaf4210: `goth_node`) and A its aligned byte (+560):
    ///
    /// - The type 73: `D3U_vec2::argument` of slot 348 of `t` (`DCM2_t_node::tangent_direction(C)`, 0xaf60d0,
    ///   [`Self::t_tangent_direction`]), minus π if A is 0.
    /// - The type 80: slot 354 of `t` (`DCM2_t_node::t_curvature_derivative(C)`, 0xaf4750), negated if A is 0.
    /// - The type 75: with +568 of the value V of the star clear (slot 285, `curvature_value_g_node`), slot 351 of
    ///   `t` (`DCM2_t_node::t_curvature(C)`, 0xaf46f0), else slot 350 (`t_radius_of_curvature(C)`, 0xaf4690),
    ///   negated if A is 0. Refer to [`Self::t_curvature_of`].
    /// - The type 74 reads a slot that has no port. Each other type gives 0.0.
    ///
    /// # Panics
    ///
    /// For the type 74, and for the panics of the derivatives of the curve.
    pub(super) fn ted_star_derivative(&self, t: Id<GNode>, x: Id<DNode>) -> f64 {
        let star = self.star_of_d(x).expect("a ted star d node has its star");
        let curve = self.goth_node(star);
        let aligned = self.star_data_of(star).aligned;
        let signed = |k: f64| if aligned { k } else { -k };
        match self.d_nodes[x].kind.0 {
            73 => {
                let a = self.t_tangent_direction(t, curve).argument();
                if aligned { a } else { a - std::f64::consts::PI }
            }
            80 => signed(self.t_curvature_derivative(t, curve)),
            75 => {
                let radius = self.radius_first(self.star_third_node(star));
                signed(self.t_curvature_of(t, Some(curve), radius))
            }
            74 => super::t_node_stop(
                "DCM2_g_node::derivative_scalar of a ted star d node of the type 74 (tangent_magnitude)",
                0xaf_6680,
            ),
            _ => 0.0,
        }
    }

    /// The byte +568 of the curvature value `v` (slot 285, `curvature_value_g_node`): `true` if its first freedom
    /// holds the radius. `false` for each other node. O(1).
    fn radius_first(&self, v: Id<GNode>) -> bool {
        self.value_node(v)
            .is_some_and(|data| data.kind == ValueKind::Curvature && data.radius_first)
    }

    /// Slot 351 (`t_curvature(C)`), or slot 350 (`t_radius_of_curvature(C)`) with `radius`, of the g node `g`. O(p²)
    /// in the degree of a spline.
    ///
    /// - A t node (0xaf46f0, 0xaf4690): `DCM2_geometry::curvature(v, true, s)` (0x773870) or
    ///   `radius_of_curvature(v, true, s)` (0x773bc0) of the curve C (slot 377 for a null C) with v slot 382 and s
    ///   slot 381 (`discon_side`).
    /// - Another g node (0xaf62c0, 0xaf6210): the same functions of its own geometry with v = 0.0 and the side 2
    ///   (`DCM_PN_DEFAULT`).
    ///
    /// # Panics
    ///
    /// For the panics of the two measures.
    fn t_curvature_of(&self, g: Id<GNode>, curve: Option<Id<GNode>>, radius: bool) -> f64 {
        let globals = self.bond_globals();
        let (geometry, v, side) = if self.g_nodes[g].t_node.is_some() {
            let c = curve.or_else(|| self.t_parametric(g)).expect("a t node has its curve");
            (c, self.t_value(g), self.t_discon_side_slot(g))
        } else {
            (g, 0.0, crate::construct::spline_root::PN_DEFAULT)
        };
        let b = self.bond_geometry(geometry);
        if radius {
            crate::measure::curvature::radius_of_curvature(&b, v, side, &globals)
        } else {
            crate::measure::curvature::curvature(&b, v, side, &globals)
        }
    }

    /// `DCM2_g_node::derivative_scalar(x)` (0xaf6590) of the g node `g` with the ted d node `x`. O(1).
    ///
    /// With A the aligned byte of `x` (+312):
    ///
    /// - The type 73: `D3U_vec2::argument` of slot 348 of `g` (`DCM2_g_node::tangent_direction(null)`, 0xaf6070:
    ///   `direction(true, true)` of a line, else (0, 0)), minus π if A is 0.
    /// - The type 80: slot 354 of `g` (`DCM2_g_node::t_curvature_derivative(null)`, 0xaf64d0) makes a copy of the
    ///   geometry (slot 19) and deletes it, and gives 0.0. The `xorpd` with the sign mask makes −0.0 if A is 0.
    /// - The type 75: with +568 of the value (the g node of the pair bond, slot 285) clear, slot 351 of `g`
    ///   (`DCM2_g_node::t_curvature(null)`, 0xaf62c0), else slot 350 (`t_radius_of_curvature(null)`, 0xaf6210),
    ///   negated with `xorpd` if A is 0. Refer to [`Self::t_curvature_of`].
    /// - Each other type gives 0.0.
    ///
    /// # Panics
    ///
    /// For the panics of the curvature measures.
    pub(super) fn ted_d_derivative(&self, g: Id<GNode>, x: Id<DNode>) -> f64 {
        let aligned = self.d_nodes[x].ted.is_none_or(|class| class.aligned);
        match self.d_nodes[x].kind.0 {
            73 => {
                let direction = if self.geometry(g).kind == GeometryKind::LINE {
                    let view = self.bond_globals().view;
                    self.bond_geometry(g).line_direction(&view, true, true)
                } else {
                    Vec2::ZERO
                };
                let a = direction.argument();
                if aligned { a } else { a - std::f64::consts::PI }
            }
            80 => {
                if aligned {
                    0.0
                } else {
                    -0.0
                }
            }
            75 => {
                let value = self.bonds[self.d_nodes[x].bonds[1]].g_node;
                let k = self.t_curvature_of(g, None, self.radius_first(value));
                if aligned { k } else { -k }
            }
            _ => 0.0,
        }
    }

    /// `DCM2_t_node::tangent_direction(C)` (slot 348, 0xaf60d0) of the t node `t` on the curve `curve`: slot 61 of the
    /// geometry of C (`parametric_evaluator(v, null, &P′, null, null, true, s, false)`) with v slot 382 of `t`
    /// ([`Self::t_value`]) and s slot 381 (`discon_side`), then `D3U_vec2::normalise` (0xb5f710: (1, 0) for a length
    /// of 1e-20 or less). O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For a curve type that has no evaluator here, and for the panics of the evaluators.
    fn t_tangent_direction(&self, t: Id<GNode>, curve: Id<GNode>) -> Vec2 {
        let b = self.bond_geometry(curve);
        let globals = self.bond_globals();
        let (value, side) = (self.t_value(t), self.t_discon_side_slot(t));
        crate::system::equal_derivative::derivative(&b, &globals.view, value, side, globals.accuracy, false)
            .normalised()
    }

    /// Slot 348 of the g node `g` with a null curve: `DCM2_t_node::tangent_direction(null)` (0xaf60d0, the curve is
    /// slot 377) of a t node, else `DCM2_g_node::tangent_direction(null)` (0xaf6070): the direction of a line (slot
    /// 172 with `(true, true)`) and (0, 0) for each other geometry. O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::t_tangent_direction`].
    fn tangent_direction_of(&self, g: Id<GNode>) -> Vec2 {
        if self.g_nodes[g].t_node.is_some() {
            let curve = self.t_parametric(g).expect("a t node has its curve");
            return self.t_tangent_direction(g, curve);
        }
        if self.geometry(g).kind == GeometryKind::LINE {
            let view = self.bond_globals().view;
            return self.bond_geometry(g).direction(&view);
        }
        Vec2::ZERO
    }

    /// Slot 354 of the g node `g` with a null curve: `DCM2_t_node::t_curvature_derivative(null)` (0xaf4750, the curve
    /// is slot 377) of a t node, else `DCM2_g_node::t_curvature_derivative(null)` (0xaf64d0), which gives 0.0. O(p²)
    /// in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::t_curvature_derivative`].
    fn curvature_derivative_of(&self, g: Id<GNode>) -> f64 {
        if self.g_nodes[g].t_node.is_some() {
            let curve = self.t_parametric(g).expect("a t node has its curve");
            return self.t_curvature_derivative(g, curve);
        }
        0.0
    }

    /// `DCM2_ted_star_d_node::update_type_classes(a1, a2)` (slot 210, 0xaf3ce0) of the star d node `d` of the ted star
    /// `star` in the partition `p`. O(b) for b items of a class.
    ///
    /// Only for the first star d node (star +528) and with [`Self::modify_type_classes`]: `verify_h_type_class_data`
    /// (0x61eef0) of the first bonds of the three star d nodes. Then with h1 and h2 the first bonds of the first and
    /// of the second star d node, and c1 and c2 their components (`applies_to`, 0x61eab0): if h1 has no tc item for
    /// the active tt (`DCM2_h_node::tc_h_node`, 0x61e920), two `DCM2_tc_h_node` items (0xb39b90) go to the heads of the
    /// bond lists of the classes of `gact_node` for c1 and of `goth_node` for c2 (slot 333), and they point to each
    /// other (+80). The constructor does not make an item passive.
    ///
    /// # Panics
    ///
    /// For an end with no class of its component: the constructor of the original reads a null type node.
    pub(crate) fn update_type_classes_of_ted_star_d(&mut self, p: Id<Partition>, d: Id<DNode>, star: Id<GNode>) {
        let ds = self.star_data_of(star).d_nodes;
        let [Some(d1), Some(d2), Some(d3)] = ds else {
            return;
        };
        if d1 != d || !self.modify_type_classes(p) {
            return;
        }
        let tt = self.active_tt(p);
        for x in [d1, d2, d3] {
            self.verify_h_type_class_data(self.d_nodes[x].bonds[0]);
        }
        let (h1, h2) = (self.d_nodes[d1].bonds[0], self.d_nodes[d2].bonds[0]);
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let (c1, c2) = (self.applies_to(h1), self.applies_to(h2));
        let class = |s: &Self, g: Id<GNode>, c| {
            s.type_classes
                .type_class_unchecked(g, c, tt)
                .expect("DCM2_tc_h_node (0xb39b90) of a ted star d node needs the type node of its end")
        };
        let (t1, t2) = (class(self, gact, c1), class(self, goth, c2));
        if self.type_classes.bond_items.contains_key(&(h1, tt)) {
            return;
        }
        let a = self.insert_tc_item(t1, h1, None);
        let b = self.insert_tc_item(t2, h2, None);
        self.type_classes.items[a].partner = Some(b);
        self.type_classes.items[b].partner = Some(a);
        self.type_classes.bond_items.insert((h1, tt), a);
        self.type_classes.bond_items.insert((h2, tt), b);
    }

    /// The stop of [`Self::stop_at_override`] for a ted star d node ([`TED_STAR_D_OVERRIDES`]), a ted d node
    /// ([`TED_D_OVERRIDES`]), and a t equal derivative d node ([`T_EQUAL_DERIVATIVE_D_OVERRIDES`]). O(k) in the rows
    /// of the tables.
    ///
    /// # Panics
    ///
    /// If the class of `d` replaces `slot` with a function that has no port.
    pub(crate) fn stop_at_ted_override(&self, d: Id<DNode>, slot: u16) {
        let node = &self.d_nodes[d];
        let table = if node.ted.is_some() {
            TED_D_OVERRIDES
        } else if node.t_d.is_some_and(|c| c.kind == super::TDKind::EqualDerivative) {
            T_EQUAL_DERIVATIVE_D_OVERRIDES
        } else if self.ted_star_of(d).is_some() {
            TED_STAR_D_OVERRIDES
        } else {
            return;
        };
        if let Some(&(_, name, address)) = table.iter().find(|o| o.0 == slot) {
            super::t_node_stop(
                &format!("{name} (slot {slot} of a ted d node or a ted star d node)"),
                address,
            );
        }
    }

    /// `DCM2_t_equal_derivative_d_node::compute_output_status(s)` (slot 42, 0xaf4ee0) of the t equal derivative d node
    /// `d`. O(b) in the bonds of the t node.
    ///
    /// 1. The base status B = `DCM2_v_node::compute_output_status(s)`: the worse status of the status of `d` and `s`.
    /// 2. T = `tact`, else `toth` (slot 279 of the g nodes of the two bonds).
    /// 3. `DCM2_t_node::my_ted_star_d(type)` (0xb00ea0) of T with the value type of `d` ([`value_type_of`]): the d
    ///    node of the first bond of T from the head (all the bonds) with that type, then its slot 223
    ///    (`ted_star_d_node`). Its ted star gives the value V (`my_value_g_node`, the end of the third star d node).
    /// 4. The result is the worse status of `DCM2_g_node::implied_d_node_status` (0x5e36c0: slot 97, `dcm_status`, of
    ///    V mapped with `CSWTCH_2259`, the same table as `CSWTCH_570`) and B.
    ///
    /// # Panics
    ///
    /// With no t node at the two ends, or with no ted star d node of the type on T: the original reads a null
    /// pointer.
    pub(crate) fn t_equal_derivative_output_status(&self, d: Id<DNode>, s: i32) -> i32 {
        let base = crate::system::statuses::worse_d_node_status(self.d_nodes[d].status, s);
        let ends = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let t = ends
            .into_iter()
            .find(|&g| self.g_nodes[g].t_node.is_some())
            .expect("DCM2_t_equal_derivative_d_node::compute_output_status (0xaf4ee0) needs a t node at an end");
        let kind = value_type_of(self.d_nodes[d].kind);
        let star = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[t].bonds)
            .into_iter()
            .map(|h| self.bonds[h].d_node)
            .find(|&x| Some(self.d_nodes[x].kind) == kind)
            .and_then(|x| self.ted_star_of(x))
            .expect("DCM2_t_node::my_ted_star_d (0xb00ea0) of a t equal derivative finds its ted star d node");
        self.equal_size_output_status(self.star_third_node(star), base)
    }

    /// The star of the star d node `d` if it is a ted star, else `None`. O(1).
    #[must_use]
    pub(crate) fn ted_star_of(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        self.star_of_d(d)
            .filter(|&star| self.star_data_of(star).kind == StarKind::Ted)
    }

    /// `DCM2_ted_star_d_node::satisfied(option, a2, a3)` (slot 107, 0xaf3a00) of a star d node of the ted star `star`:
    /// `DCM2_ted_star::satisfied(0)` (0xaf4250). The result is the same for the three star d nodes. O(p²) in the
    /// degree of a spline.
    ///
    /// The value V is the end of the third star d node (slot 281 `value_g_node`, then slot 283
    /// `scalar_value_g_node`). For a scalar value: D = `derivative_scalar(T, x)` ([`Self::ted_star_derivative`]) with
    /// T the t node (slot 279 of `gact_node`) and x the second star d node (+536, slot 223 `ted_star_d_node`), then
    /// slot 381 of V (`equal_values(D, value)`, 0x952a50, [`Self::scalar_equal_values`]) with slot 380 (`value`). For a
    /// vector value (slot 283 gives null): L > |`derivative_vec_2d(T, x)` − `value()`| (`D3U_vec2::length`), with L the
    /// linear resolution ([`Self::derivative_vec_2d`], [`Self::vector_value_of`]).
    ///
    /// # Panics
    ///
    /// For the panics of the derivatives.
    pub(crate) fn ted_star_satisfied(&self, star: Id<GNode>) -> bool {
        let v = self.star_third_node(star);
        let t = self.gact_node(star);
        let x = self.star_data_of(star).d_nodes[1].expect("a ted star has three star d nodes");
        let vector = self.value_node(v).is_some_and(|data| data.kind == ValueKind::Vector);
        if vector {
            // The second branch (slot 283 gives null): L > |`derivative_vec_2d(T, x)` − `value()` of slot 282|.
            let delta = self.derivative_vec_2d(t, x) - self.vector_value_of(v);
            return self.globals.resolutions.linear > delta.length();
        }
        let derivative = self.ted_star_derivative(t, x);
        self.scalar_equal_values(v, derivative, self.scalar_value_of(v))
    }

    /// `DCM2_g_node::derivative_vec_2d(x)` (0xaf67f0) of the t node `t` with the ted star d node `x`. O(p²) in the
    /// degree of a spline.
    ///
    /// The type 76 gives slot 352 of `t` (`DCM2_t_node::tangent_vec(null)`, 0xaf6370, [`Self::t_tangent_vec`]), the
    /// type 77 slot 353 (`tangent_vec_derivative(null)`, 0xaf6430), and each other type (0, 0). Then `operator-` of
    /// the vector if the aligned byte (+560) of the ted star of `x` is 0. Measured with `gdb` in the feat session of the
    /// seed 12: the type 77 at the two ted stars of one value.
    ///
    /// # Panics
    ///
    /// For a d node that is not a ted star d node, and for the panics of the derivatives.
    pub(crate) fn derivative_vec_2d(&self, t: Id<GNode>, x: Id<DNode>) -> Vec2 {
        let star = self
            .ted_star_of(x)
            .expect("DCM2_ted_star_d_node::ted_star of a ted star d node");
        let r = match self.d_nodes[x].kind.0 {
            76 => self.t_tangent_vec(t, false),
            77 => self.t_tangent_vec(t, true),
            _ => Vec2::ZERO,
        };
        if self.star_data_of(star).aligned { r } else { -r }
    }

    /// `DCM2_t_node::tangent_vec(null)` (slot 352, 0xaf6370), or with `second` `tangent_vec_derivative(null)` (slot
    /// 353, 0xaf6430), of the t node `t`: slot 61 of the curve of `t` (slot 377) with the output P′ (or P″) only, at
    /// slot 382 (`value`) with the side of slot 381 (`discon_side`). The vector starts at (0, 0). O(p²) in the degree
    /// of a spline.
    ///
    /// # Panics
    ///
    /// For a t node with no curve, and for the panics of the evaluators.
    fn t_tangent_vec(&self, t: Id<GNode>, second: bool) -> Vec2 {
        let curve = self.t_parametric(t).expect("a t node has its curve");
        let b = self.bond_geometry(curve);
        let globals = self.bond_globals();
        let (value, side) = (self.t_value(t), self.t_discon_side_slot(t));
        crate::system::equal_derivative::derivative(&b, &globals.view, value, side, globals.accuracy, second)
    }

    /// Slot 352 (`tangent_vec(null)`), or with `second` slot 353 (`tangent_vec_derivative(null)`), of the g node `g`:
    /// [`Self::t_tangent_vec`] of a t node. The base slot 352 is the code of `tangent_direction` (0xaf6070, read in the
    /// vtable 0xe2f2d0): the direction of a line, else (0, 0). The base slot 353 (0xaf6410) gives (0, 0). O(p²) in the
    /// degree of a spline.
    fn tangent_vec_of(&self, g: Id<GNode>, second: bool) -> Vec2 {
        if self.g_nodes[g].t_node.is_some() {
            return self.t_tangent_vec(g, second);
        }
        if second {
            return Vec2::ZERO;
        }
        self.tangent_direction_of(g)
    }

    /// `DCM2_scalar_value_g_node::equal_values(a, b)` (slot 381, 0x952a50) of the scalar value `v`. O(1).
    ///
    /// With δ = |a − b|: the type 73 gives A > |`DCM2_map_into_range(δ, −π, π)`| (A the angular resolution, manager
    /// globals +96), the type 74 gives L > δ (L the linear resolution, +88), and each other type A > δ. Each compare
    /// is `comisd` with `seta`, thus a NaN gives `false`.
    pub(crate) fn scalar_equal_values(&self, v: Id<GNode>, a: f64, b: f64) -> bool {
        let r = &self.globals.resolutions;
        let delta = (a - b).abs();
        match self
            .value_node(v)
            .expect("a value g node has its data")
            .dimension_type
            .0
        {
            73 => r.angular > crate::system::patterns::map_into_range(delta, -PI, PI).abs(),
            74 => r.linear > delta,
            _ => r.angular > delta,
        }
    }

    /// `DCM2_ted_d_node::satisfied(option, a2, a3)` (slot 107, 0xaf35c0) of the ted d node `d`. O(1).
    ///
    /// With D = `derivative_scalar(g, d)` ([`Self::ted_d_derivative`]) of the g node of the first bond and V the value
    /// of the scalar value at the pair bond (slot 283, then slot 380): the types 75 and 80 give L > |D − V|, and the
    /// type 73 gives A > |`DCM2_map_into_range(D − V, −π, π)`|. Each other type gives `false`.
    ///
    /// # Panics
    ///
    /// For the panics of the derivative.
    pub(crate) fn ted_d_satisfied(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g, v) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let r = &self.globals.resolutions;
        match self.d_nodes[d].kind.0 {
            75 | 80 => {
                let derivative = self.ted_d_derivative(g, d);
                r.linear > (derivative - self.scalar_value_of(v)).abs()
            }
            73 => {
                let derivative = self.ted_d_derivative(g, d);
                let delta = derivative - self.scalar_value_of(v);
                r.angular > crate::system::patterns::map_into_range(delta, -PI, PI).abs()
            }
            _ => false,
        }
    }

    /// `DCM2_t_equal_derivative_d_node::satisfied(option, a2, a3)` (slot 107, 0xaf4b10) of the t equal derivative d
    /// node `d`, with g1 the g node of the first bond (+120), g2 the g node of its pair, and Z the bit 0x10 of the
    /// flags of the data (+120, the alignment 0). O(p²) in the degree of a spline.
    ///
    /// - The type 19: a₁ = `argument` of slot 348 of g1 ([`Self::tangent_direction_of`]), minus π without Z, and a₂ the
    ///   same of g2 with no change. The result is A > |`DCM2_map_into_range(a₁ − a₂, −π, π)`|.
    /// - The type 36: k₁ = slot 354 of g1 ([`Self::curvature_derivative_of`]), negated without Z (`xorpd`), and k₂ of
    ///   g2. The result is L > |k₁ − k₂|.
    /// - The type 20: the same as the type 36 with slot 351 (`t_curvature`, [`Self::t_curvature_of`]).
    /// - The types 21 and 22: the vectors a and b of slot 352 (`tangent_vec`), or slot 353 for 22, of g1 and of g2
    ///   ([`Self::tangent_vec_of`]), a multiplied by −1.0 without Z. The result is L > |aₓ − bₓ| and L > |a_y − b_y|.
    ///
    /// # Panics
    ///
    /// For the panics of the derivatives.
    pub(crate) fn t_equal_derivative_satisfied(&self, d: Id<DNode>) -> bool {
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let aligned = self.d_nodes[d].data.flags & crate::model::dimension::flags::MEASURED_SIDE != 0;
        let r = &self.globals.resolutions;
        match self.d_nodes[d].kind.0 {
            19 => {
                let mut a1 = self.tangent_direction_of(g1).argument();
                if !aligned {
                    a1 -= PI;
                }
                let a2 = self.tangent_direction_of(g2).argument();
                r.angular > crate::system::patterns::map_into_range(a1 - a2, -PI, PI).abs()
            }
            36 => {
                let mut k1 = self.curvature_derivative_of(g1);
                let k2 = self.curvature_derivative_of(g2);
                if !aligned {
                    k1 = -k1;
                }
                r.linear > (k1 - k2).abs()
            }
            20 => {
                // +328 (`is_curvature`, 0x50f740) is 1 from `make_t_equal_derivative_d_node`: only
                // `DCM2_curvature_value_g_node::set_is_curvature` (0x31ef80) of the numeric rows changes it. Thus
                // slot 351 (`t_curvature`) of g1 and then of g2.
                let mut k1 = self.t_curvature_of(g1, None, false);
                let k2 = self.t_curvature_of(g2, None, false);
                if !aligned {
                    k1 = -k1;
                }
                r.linear > (k1 - k2).abs()
            }
            21 | 22 => {
                let second = self.d_nodes[d].kind.0 == 22;
                let mut a = self.tangent_vec_of(g1, second);
                let b = self.tangent_vec_of(g2, second);
                if !aligned {
                    // `D3U_vec2::operator*=(-1.0)`.
                    a = a * -1.0;
                }
                r.linear > (a.x - b.x).abs() && r.linear > (a.y - b.y).abs()
            }
            _ => false,
        }
    }

    /// `DCM2_t_node::t_curvature_derivative(C)` (slot 354, 0xaf4750) of the t node `t` on the curve `curve`:
    /// `DCM2_geometry::curvature_derivative(&k′, v, true, 2)` (0x7757e0) with v slot 382 of `t`. The start value of
    /// k′ is 0.0. O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For the panics of [`crate::measure::curvature::curvature_derivative`].
    fn t_curvature_derivative(&self, t: Id<GNode>, curve: Id<GNode>) -> f64 {
        let globals = self.bond_globals();
        let b = self.bond_geometry(curve);
        crate::measure::curvature::curvature_derivative(
            &b,
            self.t_value(t),
            crate::construct::spline_root::PN_DEFAULT,
            &globals,
        )
        .1
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::t_nodes::TDKind;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with t nodes, the line 1 along `direction`, the ellipse 2 (the centre (0, 0), the major direction
    /// (1, 0), the radii 2 and 1), and the EQUAL_DIRECTION 9 of the line and the ellipse with the help parameter π/2
    /// on the ellipse. The ellipse end of the d node is an llt node.
    fn line_and_ellipse(direction: [f64; 2]) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 3.0], direction)),
            (2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0)),
        ]);
        app.dimensions.insert(9, (DType::EqualDirection, 0.0));
        app.help_parameters.borrow_mut().insert((9, 2), FRAC_PI_2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        s.globals.backdoor.create_t_nodes = true;
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("an EQUAL_DIRECTION");
        (s, d)
    }

    /// The value g node that the activate made: the value at the head of the unknown list after the stars.
    fn value_of(s: &System<TestApp>, d: Id<DNode>) -> Id<GNode> {
        let p = s.partition_of_d(d);
        nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)
            .into_iter()
            .find(|&g| s.value_node(g).is_some())
            .expect("the activate makes a value g node")
    }

    #[test]
    fn each_equal_derivative_has_the_value_type_of_find_value_g() {
        let types = [19, 20, 21, 22, 36, 6].map(|k| value_type_of(ConstraintKind(k)).map(|t| t.0));
        assert_eq!(types, [Some(73), Some(75), Some(76), Some(77), Some(80), None]);
    }

    #[test]
    fn the_activate_joins_the_line_and_the_llt_node_through_one_value() {
        let (mut s, d) = line_and_ellipse([1.0, 0.0]);
        assert!(s.d_nodes[d].t_d.is_some_and(|c| c.kind == TDKind::EqualDerivative));
        let [line, llt] = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        assert!(s.g_nodes[line].t_node.is_none() && s.g_nodes[llt].t_node.is_some());
        s.activate_t_equal_derivative(d);
        let v = value_of(&s, d);
        let data = s.value_node(v).expect("a value g node");
        assert_eq!(
            (data.kind, data.dimension_type),
            (ValueKind::Scalar, ConstraintKind::TANGENT_DIRECTION)
        );
        let mut ds: Vec<_> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[v].bonds)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .collect();
        ds.sort_by_key(|&x| s.d_nodes[x].ted.is_none());
        let [ted, star_d] = [ds[0], ds[1]];
        assert_eq!(
            s.d_nodes[ted].ted,
            Some(TedDNodeClass {
                parent: d,
                aligned: true
            })
        );
        assert_eq!(s.bonds[s.d_nodes[ted].bonds[0]].g_node, line);
        let star = s.ted_star_of(star_d).expect("a ted star");
        let ends = s
            .star_data_of(star)
            .d_nodes
            .map(|x| s.bonds[s.d_nodes[x.expect("three")].bonds[0]].g_node);
        let curve = s.t_parametric(llt).expect("the ellipse");
        assert_eq!(ends, [llt, curve, v]);
        assert!(ends.iter().all(|&g| g != line));
        for x in [ted, star_d] {
            assert_eq!(s.d_nodes[x].kind, ConstraintKind::TANGENT_DIRECTION);
        }
        // At t = π/2 the tangent of the ellipse is (−1, 0), against the line: the alignment is 1, the measured side
        // is clear, and the star of the second end is not aligned. Thus π − π = 0 and the angle 0 of the line.
        assert!(!s.star_data_of(star).aligned);
        assert_eq!(s.scalar_value_of(v).to_bits(), 0.0_f64.to_bits());
        assert!(s.ted_d_satisfied(ted) && s.ted_star_satisfied(star) && s.t_equal_derivative_satisfied(d));
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.d_nodes[d].s_status[k], NodeStatus::Redundant as i32);
        assert!(s.d_passive(d));
    }

    #[test]
    fn a_perpendicular_line_gives_the_mean_of_the_two_angles_near_the_first() {
        // The tangent (−1, 0) and the line (0, 1) have the scalar product 0: the alignment 0 sets the measured side,
        // and the star stays aligned. The angles are π/2 (the line, first) and π, thus the mean (π/2 + π)/2.
        let (mut s, d) = line_and_ellipse([0.0, 1.0]);
        s.activate_t_equal_derivative(d);
        let v = value_of(&s, d);
        let first = FRAC_PI_2;
        let second = crate::system::patterns::map_into_range(PI - first, -PI, PI) + first;
        let mean = crate::system::patterns::map_into_range((first + second) / 2.0, -PI, PI);
        assert_eq!(s.scalar_value_of(v).to_bits(), mean.to_bits());
        assert!(!s.t_equal_derivative_satisfied(d));
    }

    #[test]
    fn the_equal_values_of_an_angle_wrap_at_two_pi() {
        let (mut s, d) = line_and_ellipse([1.0, 0.0]);
        s.activate_t_equal_derivative(d);
        let v = value_of(&s, d);
        assert!(s.scalar_equal_values(v, PI - 1.0e-12, -PI + 1.0e-12));
        assert!(!s.scalar_equal_values(v, 0.5, -0.5));
    }

    #[test]
    fn the_curvature_value_keeps_the_reciprocal_in_its_second_freedom() {
        // The circle 1 (radius 4) is not an alias parametric: its end gets a ted d node. The ellipse 2 gets a ted star
        // on its llt node at the help parameter π/2, where its curvature is a/b² = 2.
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Circle([0.0, 5.0], 4.0)),
            (2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0)),
        ]);
        app.dimensions.insert(9, (DType::EqualCurvature, 0.0));
        app.help_parameters.borrow_mut().insert((9, 2), FRAC_PI_2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        s.globals.backdoor.create_t_nodes = true;
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("an EQUAL_CURVATURE");
        s.activate_t_equal_derivative(d);
        let v = value_of(&s, d);
        let data = s.value_node(v).expect("a value g node").clone();
        assert_eq!(
            (data.kind, data.dimension_type),
            (ValueKind::Curvature, ConstraintKind::T_CURVATURE)
        );
        // The mean of the two curvatures with the signs of the alignment, and its reciprocal in the second freedom.
        let x = s.scalar_value_of(v);
        assert_eq!(data.second_start.to_bits(), (1.0 / x).to_bits());
        let ted = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[v].bonds)
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .find(|&x| s.d_nodes[x].ted.is_some())
            .expect("a ted d node on the circle");
        assert_eq!(s.bonds[s.d_nodes[ted].bonds[0]].g_node, g1);
        let k1 = s.ted_d_derivative(g1, ted);
        assert_eq!(k1.to_bits(), 0.25_f64.to_bits(), "the curvature of the circle");
        assert!(s.ted_d_satisfied(ted) == (s.globals.resolutions.linear > (k1 - x).abs()));
        // A value less than Lg in magnitude takes ±1/Lg as its reciprocal.
        s.scalar_value_set_start_value(v, -0.0);
        let second = s.value_node(v).expect("a value g node").second_start;
        assert_eq!(second.to_bits(), (1.0 / s.globals.linear_accuracy).to_bits());
        s.scalar_value_set_start_value(v, -1.0e-300);
        let second = s.value_node(v).expect("a value g node").second_start;
        assert_eq!(second.to_bits(), (-1.0 / s.globals.linear_accuracy).to_bits());
    }

    /// The EQUAL_FIRST_DERIVATIVE of two ellipses with t nodes: a vector value (`DCM2_vec_2d_value_g_node`) of the
    /// type 76 with a ted star on each llt node, and the mean of the two tangent vectors as its start vector.
    #[test]
    fn the_equal_first_derivative_of_two_ellipses_has_a_vector_value() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0)),
            (2, Shape::Ellipse([5.0, 0.0], [1.0, 0.0], 3.0, 1.0)),
        ]);
        app.dimensions.insert(9, (DType::EqualFirstDerivative, 0.0));
        app.help_parameters.borrow_mut().insert((9, 1), FRAC_PI_2);
        app.help_parameters.borrow_mut().insert((9, 2), FRAC_PI_2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("an ellipse");
        s.globals.backdoor.create_t_nodes = true;
        let d = s
            .add_d(AppPtr::from_addr(9), g1, g2)
            .expect("an EQUAL_FIRST_DERIVATIVE");
        s.activate_t_equal_derivative(d);
        let v = value_of(&s, d);
        let data = s.value_node(v).expect("a value g node").clone();
        assert_eq!(
            (data.kind, data.dimension_type),
            (ValueKind::Vector, ConstraintKind::TANGENT_VEC)
        );
        assert_eq!(s.geometry(v).kind, GeometryKind::VECTOR);
        let stars: Vec<_> = nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[v].bonds)
            .into_iter()
            .map(|h| {
                s.ted_star_of(s.bonds[h].d_node)
                    .expect("a ted star d node at each bond")
            })
            .collect();
        assert_eq!(
            stars.len(),
            2,
            "both ends are llt nodes: two ted stars and no ted d node"
        );
        // The derivatives at π/2 are (−a, b cos π/2) along the major axis, with the sign of the aligned byte.
        let derivatives: Vec<_> = stars
            .iter()
            .map(|&star| {
                let x = s.star_data_of(star).d_nodes[1].expect("three star d nodes");
                s.derivative_vec_2d(s.gact_node(star), x)
            })
            .collect();
        let sum = derivatives[0] + derivatives[1];
        let mean = Vec2::new(sum.x / 2.0, sum.y / 2.0);
        assert_eq!(
            data.vector.start.map(f64::to_bits),
            [mean.x.to_bits(), mean.y.to_bits()]
        );
        let mut lengths = [derivatives[0].x.abs(), derivatives[1].x.abs()];
        lengths.sort_by(f64::total_cmp);
        assert_eq!(lengths, [2.0, 3.0], "the major radii of the two ellipses");
        assert!(
            stars.iter().all(|&star| !s.ted_star_satisfied(star)),
            "|(−2, 0)| and |(−3, 0)| differ"
        );
        assert!(!s.t_equal_derivative_satisfied(d));
    }

    #[test]
    fn the_tables_name_the_slots_of_the_three_classes() {
        for table in [TED_STAR_D_OVERRIDES, TED_D_OVERRIDES, T_EQUAL_DERIVATIVE_D_OVERRIDES] {
            assert!(table.windows(2).all(|w| w[0].0 < w[1].0));
            assert!(!table.iter().any(|o| matches!(o.0, 51 | 52 | 107 | 210)));
        }
    }
}
