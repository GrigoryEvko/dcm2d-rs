//! The relative transform (task B.4, part s): the relative transform node and the EQUAL_RELATIVE_TRANSFORM d node.
//!
//! A relative transform node (`DCM2_relative_transform_node`, 0x230 bytes, vtable 0xe12958) is a g node with a
//! `DCM2_relative_transform` geometry (type 26, 0x1C8 bytes, vtable 0xe121b8). The geometry holds a `DCM2_transform_2d`
//! at +392 and the code of the last `relative_transform_transform` at +448. An EQUAL_RELATIVE_TRANSFORM (30) d node
//! (`DCM2_equal_relative_transform`, 0x158 bytes, vtable 0xe13500) joins two geometries and has the relative transform
//! node as its third geometry.
//!
//! The three tables of this module give the slots of the three classes that differ from their base classes, read in
//! the relocations of `.data.rel.ro`.
//!
//! # The path of the add (measured with `gdb` in `p4_relative_transform`)
//!
//! After `DCM2_idimension_system::add_relative_transform` (0x94d2f0), the geometry has the type 26, the type bit
//! 0x1000000, the frustum byte +32 = 1 (an application geometry), and the creation number 8 (the next number after the
//! seven points). The transform has the offsets 0, the identity scale, (c, s) = (1, 0), and the translation
//! (0.5, 1.5) of the start matrix. The code +448 is 0. The node fields +528 thru +552 are 0.
//!
//! # The path of the solve (measured with `gdb` in `p4_relative_transform`)
//!
//! The port does the steps 1 and 2 (slot 89 is in [`super::ert_star`], the pre-resolve is in
//! [`super::pre_resolve_general`]) and step 3 with the type classes of the stars (refer to the modules `passes` and
//! `diamonds`, and to [`super::type_classes`]). The resolve stops before step 4, at the satisfied test of a star d
//! node (task B.4). The trace had breakpoints on the functions
//! of the three classes, of the star, and of the relative transform passes. Each step gives the function and its
//! caller.
//!
//! 1. `prune_identity` (0x632cd0, from `partition` 0x6ac7b6), slot 194 of the node (0x94b980, from the list
//!    initialise 0x7258f6), then for each d node slot 52 (0x94bde0) and slot 89 (0x94c230), from
//!    `DCM2_d_node::initialise` (0x414802).
//! 2. The pre-resolve: `DCM2_pre_resolve_general` (0x861a20) with `prune_identity`, `prune_equivalent` (0x62eb20),
//!    two `DCM2_do_pre_resolve(g)` (0x8615e0, from 0x862fbe and 0x861756), and three `DCM2_do_pre_resolve(d)`
//!    (0x861690, from 0x86175e thru 0x86176e, in `DCM2_star_d_node::pre_resolve_and_passify` 0x861720).
//! 3. `prune_overconstrained` (0x644410): `DCM2_imply_constraints_from_fixed_rt_nodes` (0x94f4b0),
//!    `prune_identity`, `prune_equivalent`, `DCM2_rt_diamond_searcher::find_diamonds` (0x951510, in the prune of each
//!    `DCM_re_evaluate`, not in the prunes after the solve or of the balance),
//!    `DCM2_mark_unresolvable_relative_transforms` (0x6b3180), `DCM2_rt_spider` (0xa1c360), and
//!    `DCM2_prune_constraints_from_fixed_rt_nodes` (0x9503f0).
//! 4. Slot 178 of the node (`mark_resolved`, 0x94ba00, from `resolve_level` 0x637bdb) makes a
//!    `DCM2_instance_set_split_data` (0x664220). Slot 174 (`resolve`, 0x94bef0) from `resolve_more` (0x64a4a4), then
//!    `set_transients` (0x94cfc0), then slot 174 again from `split_off_two_point` (0x664630).
//! 5. Two times: slot 213 (0x94ba80) from 0x72ad46, slot 38 of the geometry (`apply_transform`, 0x94a8d0), slot 185
//!    (`compute`, 0x94b8c0, from `compute_node` 0x64ae25), slot 214 (0x94bac0), and slot 38 again.
//! 6. Slot 42 of the d nodes (0x94bd80) five or seven times, and slot 181 of the geometry (`satisfied`, 0x94ad00) two
//!    or three times.
//! 7. After the solve, `pre_resolve` and the prune run again with no other function of these classes.
//! 8. `DCM_erase_d` and `DCM_erase_g`: slot 37 of each d node (0x94bb70), slot 37 of the node (0x94b970), the erase of
//!    each star (0x94b950), and slot 21 of the erased d node (0x94bb40). `DCM_constraint_balance` runs the pre-resolve
//!    and the prune five times.
//!
//! No call of `construct_and_store` (0x53f0c0), of `relative_transform_equation` (0x3fcbb0), of the constructors of
//! `DCM2_equal_relative_transform_star` (0x94d110, 0x94d180), or of slot 165 (`resolvable`, 0x94b990) occurred.
//!
//! # The abort tests (measured with `gdb` in `p4_relative_transform`)
//!
//! The count of the calls of `DCM2_user_abort` (0x55b210) at the entry of each function. Each call gives one
//! `abort_dcm` entry of the record.
//!
//! | Function | First solve | Second solve |
//! |---|---|---|
//! | slot 89 of each d node | 4 | 350 |
//! | `DCM2_pre_resolve_general` | 14 | 357 |
//! | `prune_overconstrained` and 0x94f4b0 | 14 | 357 |
//! | `find_diamonds` (0x951510) | 69 | 411 |
//! | `DCM2_mark_unresolvable_relative_transforms` (0x6b3180) | 126 | 468 |
//! | `DCM2_rt_spider` (0xa1c360) | 148 | 490 |
//! | `DCM2_prune_constraints_from_fixed_rt_nodes` (0x9503f0) | 156 | 498 |
//! | slot 178 (`mark_resolved`) | 224 | 565 |
//! | slot 174 (`resolve`), two calls | 225 | 566 |
//! | slot 185 (`compute`), two calls | 234 and 251 | 587 and 608 |
//! | the pre-resolve and the prune after the solve | 265 | 618 |
//!
//! The prune after the first solve calls only 0x94f4b0 of the five passes. The later prunes start at the counts 618,
//! 796, 974, 1064, 1232, 1399, 1566, and 1733. Those at 974 and 1733 call only 0x94f4b0. The others call 0x94f4b0,
//! 0x6b3180, 0xa1c360, and 0x9503f0, but not `find_diamonds`. The `gdb` backtrace gives the caller of `find_diamonds`:
//! `prune_overconstrained` (0x64550d) calls `DCM2_constraints_implied_by_pin` (0x84ea50), which calls
//! `DCM2_ert_diamonds` (0x951a40, from 0x84ec7b), which calls `find_diamonds` (from 0x951ab6).

mod diamonds;
mod passes;
pub mod split;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, GNode, Geometry};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::model::transform::Transform2d;

/// The data of a relative transform geometry: `DCM2_relative_transform` (+392 thru +451, constructor 0x94a570).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RelativeTransformGeometry {
    /// The transform (+392 thru +447). The constructor writes the identity. `update_cached_value` (slot 175,
    /// 0x94a2b0) writes the answer of the application.
    pub transform: Transform2d,
    /// The code of the last `relative_transform_transform` (+448): 0 (specified) or 1 (identity). The constructor
    /// writes 0.
    pub code: i32,
}

impl RelativeTransformGeometry {
    /// The fields of a new `DCM2_relative_transform` (0x94a570): the identity transform and the code 0.
    pub const NEW: Self = Self {
        transform: Transform2d::IDENTITY,
        code: 0,
    };
}

/// The data of a relative transform node: `DCM2_relative_transform_node` (+528 thru +555). The add (0x94d2f0) writes
/// zero into each field.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct RelativeTransformData {
    /// The qword +528. No function of the add or of the transients reads it.
    pub qword_528: u64,
    /// The two transient bonds (+536, +544): `set_transients` (0x94cfc0) writes the h nodes (d node +120) of its two
    /// d nodes, and `reset_transients` (0x94cf50) activates them.
    pub transients: [Option<Id<Bond>>; 2],
    /// The number of transient bonds (+552)
    pub transient_count: i32,
}

/// The data of a `DCM2_equal_relative_transform` (EQUAL_RELATIVE_TRANSFORM, 30, 0x158 bytes, constructor 0x94d030,
/// vtable 0xe13500).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct EqualRelativeTransformD {
    /// The relative transform node (+312): `relative_transform_node` (slot 295, 0x28b9f0)
    pub node: Id<GNode>,
    /// The star (+320): `equal_relative_transform_star` (slots 280, 285, and 296, 0x94b8e0). The constructor writes
    /// null, and `null_star_pointer` (slot 284, 0x94d400) clears it.
    pub star: Option<Id<GNode>>,
    /// The two qwords +328 and +336. The constructor writes 0.
    pub qwords_328: [u64; 2],
}

/// One slot of a class of the relative transform that differs from the base class.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct RelativeTransformSlot {
    /// The slot
    pub slot: u16,
    /// The name of the function
    pub name: &'static str,
    /// The address of the function
    pub address: u32,
    /// `true` if the port dispatches the slot to its own function. Else a base function of the port stops at the slot.
    pub ported: bool,
}

/// Make one row of a table of this module.
const fn row(slot: u16, name: &'static str, address: u32, ported: bool) -> RelativeTransformSlot {
    RelativeTransformSlot {
        slot,
        name,
        address,
        ported,
    }
}

/// The slots of `DCM2_relative_transform_node` (0xe12958) that differ from `DCM2_g_node` (0xe0cb18), slots 2 to 370.
/// The slots 367 thru 370 are the slots of `DCM2_pin_hub`, which the base class does not have.
///
/// The port functions of the ported rows: the field `GNode::relative_transform` (152), the compute of slot 185
/// (0x94b8c0 gives 1 and changes nothing, refer to `System::g_node_compute`), and
/// `initialise_relative_transform_node` (194).
pub const RELATIVE_TRANSFORM_G_SLOTS: &[RelativeTransformSlot] = &[
    row(37, "DCM2_relative_transform_node::clean_up", 0x94_b970, true),
    row(
        152,
        "DCM2_relative_transform_node::relative_transform_node",
        0x94_d3c0,
        true,
    ),
    row(165, "DCM2_relative_transform_node::resolvable", 0x94_b990, true),
    row(174, "DCM2_relative_transform_node::resolve", 0x94_bef0, true),
    row(178, "DCM2_relative_transform_node::mark_resolved", 0x94_ba00, true),
    row(185, "DCM2_relative_transform_node::compute", 0x94_b8c0, true),
    row(194, "DCM2_relative_transform_node::initialise", 0x94_b980, true),
    row(
        213,
        "DCM2_relative_transform_node::passify_transient_bonds",
        0x94_ba80,
        true,
    ),
    row(
        214,
        "DCM2_relative_transform_node::activate_transient_bonds",
        0x94_bac0,
        true,
    ),
    row(264, "DCM2_pin_hub::pin_hub", 0x7a_54f0, false),
    row(318, "DCM2_relative_transform_node::generate_foa_data", 0x53_49d0, false),
    row(358, "DCM2_relative_transform_node::export_class", 0x59_4fc0, false),
    row(
        361,
        "DCM2_relative_transform_node::requires_export_pass_two",
        0x59_6e50,
        false,
    ),
    row(
        362,
        "DCM2_relative_transform_node::export_class_pass_two",
        0x59_6e70,
        false,
    ),
    row(363, "DCM2_relative_transform_node::export_name", 0x94_d3f0, false),
    row(367, "DCM2_relative_transform_node::equal_multipliers", 0x94_d3d0, false),
    row(
        368,
        "DCM2_relative_transform_node::relative_multiplier",
        0x94_d3e0,
        false,
    ),
    row(369, "DCM2_pin_hub::pattern_reference", 0x7a_54d0, false),
    row(370, "DCM2_pin_hub::value_dimensioned", 0x7a_54e0, false),
];

/// The slots of the geometry `DCM2_relative_transform` (0xe121b8) that differ from the plain `DCM2_geometry`
/// (0xdda6f8), slots 2 to 199.
///
/// The port functions of the ported rows: `read_relative_transform` (175) and `relative_transform_satisfied` (181).
pub const RELATIVE_TRANSFORM_GEOMETRY_SLOTS: &[RelativeTransformSlot] = &[
    row(38, "DCM2_relative_transform::apply_transform", 0x94_a8d0, false),
    row(
        44,
        "DCM2_relative_transform::update_geometry_positions_and_transforms",
        0x82_58d0,
        false,
    ),
    row(107, "DCM2_relative_transform::rel_trans_initialise", 0x94_a1e0, false),
    row(175, "DCM2_relative_transform::update_cached_value", 0x94_a2b0, true),
    row(
        181,
        "DCM2_relative_transform::relative_transform_satisfied",
        0x94_ad00,
        true,
    ),
    row(
        182,
        "DCM2_relative_transform::relative_transform_centre_satisfied",
        0x94_b730,
        false,
    ),
    row(
        183,
        "DCM2_relative_transform::relative_transform_angle_satisfied",
        0x94_b5b0,
        false,
    ),
    row(
        184,
        "DCM2_relative_transform::relative_transform_type",
        0x94_a180,
        false,
    ),
    row(
        185,
        "DCM2_relative_transform::initial_relative_transform",
        0x94_a1c0,
        false,
    ),
    row(
        186,
        "DCM2_relative_transform::set_initial_relative_transform",
        0x94_b8b0,
        false,
    ),
];

/// The slots of `DCM2_equal_relative_transform` (0xe13500) that differ from `DCM2_d_node` (0xdb7590), slots 2 to 332.
///
/// The port functions of the ported rows: the erase in `erase_all` (21), `equal_relative_transform_compute_output_status` (42),
/// `activate_equal_relative_transform` (52),
/// `prepare_equal_relative_transform_for_resolve` (89), the base flood fill, which adds the third geometry (174), and
/// the field `System::equal_relative_transforms` (280, 284, 285, 295, and 296).
pub const EQUAL_RELATIVE_TRANSFORM_D_SLOTS: &[RelativeTransformSlot] = &[
    row(21, "DCM2_equal_relative_transform::erase", 0x94_bb40, true),
    row(37, "DCM2_equal_relative_transform::clean_up", 0x94_bb70, true),
    row(
        42,
        "DCM2_equal_relative_transform::compute_output_status",
        0x94_bd80,
        true,
    ),
    row(52, "DCM2_equal_relative_transform::activate", 0x94_bde0, true),
    row(
        89,
        "DCM2_equal_relative_transform::prepare_for_resolve",
        0x94_c230,
        true,
    ),
    row(
        133,
        "DCM2_equal_relative_transform::construct_and_store",
        0x53_f0c0,
        false,
    ),
    row(
        149,
        "DCM2_equal_relative_transform::export_dependencies",
        0x36_1700,
        false,
    ),
    row(150, "DCM2_equal_relative_transform::export_class", 0x36_2280, false),
    row(151, "DCM2_equal_relative_transform::export_name", 0x94_d430, false),
    row(174, "DCM2_equal_relative_transform::third_gnode", 0x94_d420, true),
    row(
        246,
        "DCM2_equal_relative_transform::equal_relative_transform",
        0x94_d410,
        false,
    ),
    row(
        280,
        "DCM2_equal_relative_transform::equal_relative_transform_star",
        0x94_b8e0,
        true,
    ),
    row(284, "DCM2_equal_relative_transform::null_star_pointer", 0x94_d400, true),
    row(
        285,
        "DCM2_equal_relative_transform::equal_relative_transform_star",
        0x94_b8e0,
        true,
    ),
    row(294, "DCM2_equal_relative_transform::pin_multiplier", 0x94_b8d0, false),
    row(
        295,
        "DCM2_equal_relative_transform::relative_transform_node",
        0x28_b9f0,
        true,
    ),
    row(
        296,
        "DCM2_equal_relative_transform::equal_relative_transform_star",
        0x94_b8e0,
        true,
    ),
    row(307, "DCM2_equal_relative_transform::get_g", 0x28_a140, false),
];

/// Find the row of `slot` in `table` that has no port. O(k) in the rows of the table.
fn unported(table: &[RelativeTransformSlot], slot: u16) -> Option<&RelativeTransformSlot> {
    table.iter().find(|row| row.slot == slot && !row.ported)
}

impl<F: Application> System<F> {
    /// `DCM_add_relative_transform(ds, ap)` (0x39a6d0): a relative transform node. The manager function
    /// `DCM2_idim_sys_manager::add_relative_transform` (0x68d260) calls the partition function of the main partition
    /// (manager +16), then deletes the two checkers.
    ///
    /// Slot 6 (`allowed_to_add_g`) and slot 29 (`new_g_node`) of the manager are the base functions, thus the result
    /// is never null. The node has no geometry, thus it gets no partition of a geometry. The add calls
    /// `relative_transform_transform` one time. O(n) in the nodes of the main partition, for the reset.
    pub fn add_relative_transform(&mut self, ap: AppPtr) -> Option<Id<GNode>> {
        let main = self.main;
        let node = self.add_relative_transform_to_partition(main, ap);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        Some(node)
    }

    /// The partition function `DCM2_idimension_system::add_relative_transform(ap)` (0x94d2f0). O(n) in the nodes of
    /// the partition, for the reset.
    ///
    /// 1. The g node constructor (0x5e4ee0) with the type 26 and the flags 0: `make_geometry_data` (0x5e4750) makes a
    ///    `DCM2_relative_transform` (0x94a570) with the last argument 0, thus an application geometry with the pointer
    ///    `ap`. The node goes into the list `unknown` (+56) of the partition and gets its creation number.
    /// 2. The node gets the vtable 0xe12958 and zero in +528 thru +552.
    /// 3. The base `DCM2_g_node::update_cache(true, true, true, 0)` (0x5e41e0): the geometry read (slot 175) is
    ///    [`Self::read_relative_transform`].
    /// 4. `reset(false, false, true, false)` of the partition.
    fn add_relative_transform_to_partition(&mut self, p: Id<Partition>, ap: AppPtr) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::RELATIVE_TRANSFORM, ap, false);
        geometry.relative_transform = Some(RelativeTransformGeometry::NEW);
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        self.g_nodes[node].relative_transform = Some(Box::new(RelativeTransformData::default()));
        self.update_g_cache(node, true, 0);
        self.reset(p, true);
        node
    }

    /// Slot 175 of a relative transform geometry of the application: `DCM2_relative_transform::update_cached_value`
    /// (0x94a2b0). O(1).
    ///
    /// The frustum wrapper (0x55ff60) calls `relative_transform_transform(m, ap)` through the application frustum
    /// (0x542720). The code 0 (specified) writes the matrix into the transform with
    /// `DCM2_transform_2d::set_transform(m, A, E, null, null, null)` (0xb17670), with the angular resolution A (manager
    /// globals +96) and the relative tolerance E (+104). The function ignores the rigidity result. Then the code goes
    /// into +448, and the code 1 (identity) writes the identity into the transform. Each other code keeps the
    /// transform. The caller does not call this function for an internal geometry.
    ///
    /// # Panics
    ///
    /// If `node` has no relative transform geometry.
    pub(crate) fn read_relative_transform(&mut self, node: Id<GNode>) {
        let app = self.geometry(node).app;
        let (code, matrix) = self.app.relative_transform_transform(app);
        let resolutions = self.globals.resolutions;
        let data = self
            .geometry_mut(node)
            .relative_transform
            .as_mut()
            .expect("update_cached_value (0x94a2b0) of a geometry that is not a relative transform");
        let code = code.0;
        if code == 0 {
            let _ = data.transform.set_transform(
                Some(&matrix),
                resolutions.angular,
                resolutions.relative,
                None,
                None,
                None,
            );
        }
        data.code = code;
        if code == 1 {
            data.transform.set_identity();
        }
    }

    /// Return the transform of a relative transform node: the transform of its geometry (+392), or `None` for each
    /// other g node. O(1).
    #[must_use]
    pub fn relative_transform(&self, g: Id<GNode>) -> Option<Transform2d> {
        self.geometry(g).relative_transform.map(|data| data.transform)
    }

    /// Return the data of an EQUAL_RELATIVE_TRANSFORM d node, or `None` for each other d node. O(1).
    #[must_use]
    pub fn equal_relative_transform_d(&self, d: Id<DNode>) -> Option<&EqualRelativeTransformD> {
        self.equal_relative_transforms.get(&d)
    }

    /// The part of the constructor `DCM2_equal_relative_transform(null, g1, g2, node, list, ad)` (0x94d030) after the
    /// constructor of `DCM2_three_way_d_node` (0x40de40) with the type 30, which is `new_d_node` and the hx node of the
    /// relative transform node. O(1).
    ///
    /// The d node gets the relative transform node (+312) and zero in +320 thru +343. Then `set_n_constraints`. The
    /// dimension object is null, and the add makes no callback after `dimension_type`.
    pub(crate) fn init_equal_relative_transform_d_node(&mut self, d: Id<DNode>, node: Id<GNode>) {
        self.equal_relative_transforms.insert(
            d,
            EqualRelativeTransformD {
                node,
                star: None,
                qwords_328: [0, 0],
            },
        );
        self.set_n_constraints(d);
    }

    /// Slot 194 of a relative transform node: `DCM2_relative_transform_node::initialise()` (0x94b980). The number of
    /// transient bonds (+552) becomes 0, then the base `DCM2_g_node::initialise` (0x5fa9b0) runs. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a relative transform node.
    pub(crate) fn initialise_relative_transform_node(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let data = self.g_nodes[g]
            .relative_transform
            .as_deref_mut()
            .unwrap_or_else(|| panic!("initialise (0x94b980) of the g node {g:?}, which is not a relative transform"));
        data.transient_count = 0;
        self.initialise_base_g_node(p, g);
    }

    /// Slot 52 of an EQUAL_RELATIVE_TRANSFORM d node: `DCM2_equal_relative_transform::activate(a1)` (0x94bde0). The
    /// port calls it as `activate(true)`, as for the base function. O(1).
    ///
    /// 1. Slot 158 (`DCM2_d_node::set_n_constraints`, 0x4028c0).
    /// 2. `count_dimension(30)` (0x5a62e0) on the global data of the partition of the d node (+56).
    /// 3. If the d node has no star (slot 296, +320): slot 89, `prepare_for_resolve(a1, null, null)` (0x94c230). Refer
    ///    to [`Self::prepare_equal_relative_transform_for_resolve`].
    ///
    /// The function does not call the base activate: the bonds and the status do not change.
    ///
    /// # Panics
    ///
    /// If `d` is not an EQUAL_RELATIVE_TRANSFORM d node, and where slot 89 panics.
    pub(crate) fn activate_equal_relative_transform(&mut self, d: Id<DNode>) {
        let star = self
            .equal_relative_transforms
            .get(&d)
            .unwrap_or_else(|| panic!("activate (0x94bde0) of the d node {d:?}, which is not EQUAL_RELATIVE_TRANSFORM"))
            .star;
        self.set_n_constraints(d);
        let p = self.partition_of_d(d);
        let kind = self.d_nodes[d].kind.0;
        self.partitions[p].global_data.count_dimension(kind);
        if star.is_none() {
            self.prepare_equal_relative_transform_for_resolve(d, true);
        }
    }

    /// The stop of a base function of the port at a slot that `DCM2_relative_transform_node` overrides with a function
    /// that has no port ([`RELATIVE_TRANSFORM_G_SLOTS`]). Each other node returns. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `g` is a relative transform node and its class overrides `slot` with a function that has no port: task B.4.
    pub fn stop_at_relative_transform_slot(&self, g: Id<GNode>, slot: u16) {
        if self.g_nodes[g].relative_transform.is_none() {
            return;
        }
        if let Some(row) = unported(RELATIVE_TRANSFORM_G_SLOTS, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of a relative transform node) comes with task B.4",
                row.name, row.address
            );
        }
    }

    /// The stop of a base function of the port at a slot of the geometry that `DCM2_relative_transform` overrides with
    /// a function that has no port ([`RELATIVE_TRANSFORM_GEOMETRY_SLOTS`]). Each other geometry returns. O(k) in the
    /// rows of the table.
    ///
    /// # Panics
    ///
    /// If the geometry of `g` is a relative transform and its class overrides `slot` with a function that has no
    /// port: task B.4.
    pub fn stop_at_relative_transform_geometry_slot(&self, g: Id<GNode>, slot: u16) {
        if self.geometry(g).relative_transform.is_none() {
            return;
        }
        if let Some(row) = unported(RELATIVE_TRANSFORM_GEOMETRY_SLOTS, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of a relative transform geometry) comes with task B.4",
                row.name, row.address
            );
        }
    }

    /// `DCM2_equal_relative_transform::compute_output_status(s)` (slot 42, 0x94bd80) of the EQUAL_RELATIVE_TRANSFORM d
    /// node `d`. The result is the new public status (+216). O(1).
    ///
    /// 1. The base `DCM2_v_node::compute_output_status` (0xb85600): `DCM2_worse_d_node_status(+216, s)`.
    /// 2. The star (+320, slot 296): the worse of `DCM2_star_node::d_status` of the star (`CSWTCH_288` of its internal
    ///    status, [`super::symmetric::star_d_status`]) and the result of step 1.
    ///
    /// # Panics
    ///
    /// If `d` is not an EQUAL_RELATIVE_TRANSFORM d node, or if it has no star (the original reads the null star).
    #[must_use]
    pub fn equal_relative_transform_compute_output_status(&self, d: Id<DNode>, s: i32) -> i32 {
        let base = super::statuses::worse_d_node_status(self.d_nodes[d].status, s);
        let star = self
            .equal_relative_transform_d(d)
            .and_then(|data| data.star)
            .unwrap_or_else(|| panic!("compute_output_status (0x94bd80) of the d node {d:?} reads a null star"));
        super::statuses::worse_d_node_status(super::symmetric::star_d_status(self.s_status(star)), base)
    }

    /// The stop of `stop_at_override` for an EQUAL_RELATIVE_TRANSFORM d node ([`EQUAL_RELATIVE_TRANSFORM_D_SLOTS`]).
    /// Each other d node returns. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `d` is an EQUAL_RELATIVE_TRANSFORM d node and its class overrides `slot` with a function that has no port:
    /// task B.4.
    pub(crate) fn stop_at_equal_relative_transform_override(&self, d: Id<DNode>, slot: u16) {
        if !self.equal_relative_transforms.contains_key(&d) {
            return;
        }
        if let Some(row) = unported(EQUAL_RELATIVE_TRANSFORM_D_SLOTS, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of an EQUAL_RELATIVE_TRANSFORM d node) comes with task B.4",
                row.name, row.address
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{EQUAL_RELATIVE_TRANSFORM_D_SLOTS, RELATIVE_TRANSFORM_G_SLOTS, RELATIVE_TRANSFORM_GEOMETRY_SLOTS};
    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 and 2, the relative transform 10 with the translation (0.5, 1.5), and the dimension
    /// 20 of the type 30. Return the system and the two points.
    fn system() -> (System<TestApp>, Vec<Id<GNode>>) {
        system_with([1.0, 2.0])
    }

    /// The system of [`system`] with the point 2 at `second`.
    fn system_with(second: [f64; 2]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point(second));
        s.app
            .relative_transforms
            .insert(10, [[1.0, 0.0, 0.5], [0.0, 1.0, 1.5], [0.0, 0.0, 1.0]]);
        s.app.dimensions.insert(20, (DType::EqualRelativeTransform, 0.0));
        let g = (1..=2)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        (s, g)
    }

    #[test]
    fn the_add_reads_the_transform_one_time_and_makes_an_application_node_in_main() {
        let (mut s, _) = system();
        let _ = s.app.take_log();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        assert_eq!(s.app.take_log(), ["relative_transform_transform(10) = 0"]);
        let geometry = s.geometry(node);
        assert_eq!(geometry.kind, GeometryKind::RELATIVE_TRANSFORM);
        assert_eq!(geometry.type_bit, 0x0100_0000);
        assert!(!geometry.internal, "an application geometry");
        assert_eq!(geometry.creation_number, 3, "the next number after the two points");
        let data = geometry.relative_transform.expect("the relative transform data");
        assert_eq!(data.code, 0);
        let t = data.transform;
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 0.5, 1.5));
        assert_eq!(s.partition_of(node), s.main);
        assert_eq!(s.g_nodes[node].freedoms, 3);
        assert_eq!(
            s.g_nodes[node].relative_transform.as_deref().copied(),
            Some(Default::default())
        );
    }

    #[test]
    fn the_code_1_writes_the_identity_and_an_other_code_keeps_the_transform() {
        let (mut s, _) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        s.app.relative_transform_codes.insert(10, 2);
        s.read_relative_transform(node);
        let t = s.relative_transform(node).expect("a transform");
        assert_eq!((t.tx, t.ty), (0.5, 1.5), "the code 2 keeps the transform");
        s.app.relative_transform_codes.insert(10, 1);
        s.read_relative_transform(node);
        let t = s.relative_transform(node).expect("a transform");
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 0.0, 0.0));
        assert_eq!(s.geometry(node).relative_transform.map(|data| data.code), Some(1));
    }

    #[test]
    fn an_equal_relative_transform_has_the_node_as_third_geometry_and_no_value_callback() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let _ = s.app.take_log();
        let d = s
            .add_d3(AppPtr::from_addr(20), g[0], g[1], node)
            .expect("an EQUAL_RELATIVE_TRANSFORM d node");
        assert_eq!(s.app.take_log(), ["dimension_type(20)"]);
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::EQUAL_RELATIVE_TRANSFORM);
        assert_eq!(s.d_nodes[d].extra, [Some(node), None]);
        let data = *s.equal_relative_transform_d(d).expect("the d node data");
        assert_eq!((data.node, data.star), (node, None));
        assert_eq!(
            s.g_nodes[node].app_d_nodes,
            vec![d],
            "the hx node of the third geometry"
        );
        assert_eq!(s.g_nodes[g[0]].app_d_nodes, vec![d]);
    }

    #[test]
    fn the_initialise_of_the_node_clears_the_transient_count() {
        let (mut s, _) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        if let Some(data) = s.g_nodes[node].relative_transform.as_deref_mut() {
            data.transient_count = 2;
        }
        let p = s.partition_of(node);
        s.initialise_g_node(p, node);
        assert_eq!(
            s.g_nodes[node]
                .relative_transform
                .as_deref()
                .map(|data| data.transient_count),
            Some(0)
        );
    }

    #[test]
    fn the_activate_counts_the_type_30_and_makes_the_star_only_with_no_star() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g[0], g[1], node).expect("a d node");
        let p = s.partition_of_d(d);
        s.partitions[p].global_data.type_30 = 0;
        s.activate(d);
        assert_eq!(s.partitions[p].global_data.type_30, 1);
        let star = s.equal_relative_transform_d(d).and_then(|data| data.star);
        assert!(star.is_some(), "slot 89 made the star");
        s.activate(d);
        assert_eq!(s.partitions[p].global_data.type_30, 2, "each activate counts");
        assert_eq!(s.equal_relative_transform_d(d).and_then(|data| data.star), star);
    }

    /// A node with no active bond gives the code 4, the level 1, and the s value 2.0. Slot 178 writes the s index
    /// and the resolvable type, and slot 165 writes the resolvable type.
    #[test]
    fn a_relative_transform_node_with_no_bond_resolves_with_no_split() {
        let (mut s, _) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let data = s.instance_split_data(node);
        assert_eq!((data.code, data.level, data.s_value), (4, 1, 2.0));
        assert_eq!(s.relative_transform_mark_resolved(node), 1);
        assert_eq!(s.g_nodes[node].resolvable_type, 4);
        assert_eq!(s.g_nodes[node].s_index, 2.0);
        assert_ne!(s.g_nodes[node].flags & crate::system::resolve::S_INDEX_SET, 0);
        s.g_nodes[node].resolvable_type = 0;
        assert_eq!(s.relative_transform_resolvable(node), 4);
        assert_eq!(s.g_nodes[node].resolvable_type, 4);
    }

    /// One EQUAL_RELATIVE_TRANSFORM gives one star d node on the node (the type 65). Its gact node is a point, thus
    /// the code is 28 (the one-point split) with the level 1. A fixed node with that active bond gives the code 0.
    #[test]
    fn one_unresolved_star_d_node_of_a_point_gives_the_one_point_split() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g[0], g[1], node).expect("a d node");
        s.activate(d);
        assert_eq!(
            s.g_nodes[node].bond_counts.0[0], 1,
            "the bond of the star d node of the type 65"
        );
        let data = s.instance_split_data(node);
        assert_eq!((data.code, data.level, data.s_value), (28, 1, 2.0));
        s.g_nodes[node].fixed = crate::system::nodes::FixedState::FIXED;
        assert_eq!(s.instance_split_data(node).code, 0);
        assert_eq!(s.relative_transform_mark_resolved(node), 0);
    }

    /// The transients: `set_transients` writes the first bonds of the d nodes and the count, and slots 213 and 214
    /// make them passive and active again.
    #[test]
    fn the_transient_bonds_go_passive_and_active_again() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g[0], g[1], node).expect("a d node");
        s.activate(d);
        let h = s.bond_lists[s.g_nodes[node].bonds]
            .head()
            .expect("the bond of the star d node");
        let star_d = s.bonds[h].d_node;
        s.set_transients(node, Some(star_d), None);
        let data = s.g_nodes[node]
            .relative_transform
            .as_deref()
            .copied()
            .expect("the data");
        assert_eq!((data.transients, data.transient_count), ([Some(h), None], 1));
        assert_ne!(s.d_nodes[star_d].flags & 0x2_0000, 0);
        s.passify_transient_bonds(node);
        assert!(s.bonds[h].passive);
        assert_eq!(s.g_nodes[node].bond_counts.0[0], 0);
        s.activate_transient_bonds(node);
        assert!(!s.bonds[h].passive);
        assert_eq!(s.g_nodes[node].bond_counts.0[0], 1);
    }

    #[test]
    fn the_under_defined_bits_of_a_relative_transform_compare_its_transforms() {
        let (mut s, _) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let jiggled = crate::model::view::ApplyState(2);
        assert_eq!(s.underdefined_calculate(node, 1.0e-8, 1.0e-11, jiggled, false), 0);
        // The state 2 reads the slot 2 of the transforms: a translation of 1.0 moves the node.
        let g = s.g_nodes[node].geometry;
        s.geometries[g].slots.slots[2].tx = 1.0;
        assert_eq!(
            s.underdefined_calculate(node, 1.0e-8, 1.0e-11, jiggled, false),
            super::super::statuses::POSITION_BIT
        );
    }

    #[test]
    fn the_tables_go_by_slot() {
        for table in [
            RELATIVE_TRANSFORM_G_SLOTS,
            RELATIVE_TRANSFORM_GEOMETRY_SLOTS,
            EQUAL_RELATIVE_TRANSFORM_D_SLOTS,
        ] {
            assert!(table.windows(2).all(|w| w[0].slot < w[1].slot));
        }
    }

    #[test]
    #[should_panic(expected = "DCM2_pin_hub::pin_hub (0x7a54f0, slot 264")]
    fn the_guard_stops_at_a_slot_of_the_relative_transform_node_with_no_port() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        s.stop_at_relative_transform_slot(g[0], 264);
        s.stop_at_relative_transform_slot(node, 37);
        s.stop_at_relative_transform_slot(node, 152);
        s.stop_at_relative_transform_slot(node, 165);
        s.stop_at_relative_transform_slot(node, 185);
        s.stop_at_relative_transform_geometry_slot(node, 175);
        s.stop_at_relative_transform_slot(node, 264);
    }

    #[test]
    fn the_compute_of_a_relative_transform_node_gives_true_with_no_change() {
        let (mut s, _) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let args = crate::compute::ComputeArgs {
            normal_pass: true,
            transform_propagation: false,
            incremental: false,
            status_only: false,
        };
        assert!(s.g_node_compute(node, &args));
    }

    #[test]
    #[should_panic(expected = "DCM2_relative_transform::apply_transform (0x94a8d0, slot 38")]
    fn the_base_apply_transform_stops_at_a_relative_transform_geometry() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let t = crate::model::transform::Transform2d::IDENTITY;
        s.gm_transform(g[0], &t);
        s.transform_geometry(node, &t);
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_relative_transform::construct_and_store (0x53f0c0, slot 133")]
    fn the_guard_stops_at_a_slot_of_the_d_node_with_no_port() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g[0], g[1], node).expect("a d node");
        s.stop_at_override(d, 174);
        s.stop_at_override(d, 89);
        s.stop_at_override(d, 42);
        s.stop_at_override(d, 37);
        s.stop_at_override(d, 21);
        s.stop_at_override(d, 133);
    }

    #[test]
    fn the_case_30_of_satisfied_compares_the_transformed_first_point_with_the_second() {
        for (second, expected) in [([1.0, 2.0], false), ([0.5, 1.5], true)] {
            let (mut s, g) = system_with(second);
            let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
            let d = s.add_d3(AppPtr::from_addr(20), g[0], g[1], node).expect("a d node");
            assert_eq!(
                s.d_satisfied_measure(d),
                crate::system::satisfied::SatisfiedMeasure::Measured
            );
            assert_eq!(s.d_node_satisfied(d), expected, "the point 2 at {second:?}");
            let slot = super::super::edit::status_slot(s.globals.apply_state.0);
            s.d_nodes[d].s_status[slot] = 14;
            assert!(s.d_node_satisfied(d), "the internal status 14 gives true");
        }
    }

    #[test]
    fn the_output_status_is_the_worse_of_the_base_and_the_star() {
        let (mut s, g) = system();
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = s.add_d3(AppPtr::from_addr(20), g[0], g[1], node).expect("a d node");
        s.activate(d);
        let star = s
            .equal_relative_transform_d(d)
            .and_then(|data| data.star)
            .expect("slot 89 made the star");
        let slot = super::super::edit::status_slot(s.globals.apply_state.0);
        s.d_nodes[d].status = 11;
        for internal in [0, 3, 10, 13] {
            s.g_nodes[star].s_status[slot] = internal;
            let star_status = super::super::symmetric::star_d_status(internal);
            assert_eq!(
                s.equal_relative_transform_compute_output_status(d, 11),
                super::super::statuses::worse_d_node_status(star_status, 11),
                "the internal star status {internal}"
            );
        }
        s.g_nodes[star].s_status[slot] = 3;
        assert_ne!(
            s.equal_relative_transform_compute_output_status(d, 11),
            11,
            "an over-defined star gives a worse status"
        );
    }
}
