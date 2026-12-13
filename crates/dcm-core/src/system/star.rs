//! The star nodes of MIDPOINT (14) and SYMMETRIC (9) (task B.4, part c).
//!
//! Slot 89 (`prepare_for_resolve`) of a MIDPOINT d node makes a star: one star g node (`DCM2_midpt_star`, type 15,
//! vtable 0xdd8db0) and three star d nodes (`DCM2_midstar_d_node`, vtable 0xdf3be0). The first bond of each star d
//! node is on g1, g2, or g3, and the second bond is on the star g node. The types are 47 (`MIDSTAR_END`) for g1 and
//! g2, and 48 (`MIDSTAR_CEN`) for g3. Then the MIDPOINT d node becomes passive with the status 15.
//!
//! The star g node has 0 freedoms. The resolve and the compute of the star use the slots that [`STAR_G_OVERRIDES`]
//! and [`MIDSTAR_D_OVERRIDES`] give.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{DNode, GNode, Geometry};
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Links, NodeList, move_to_list};

mod bond;
mod compute;
mod resolve;

pub use bond::gm_distance_to_point;
pub use compute::am_i_translation_only;

/// The class of a star g node: the vtable that its constructor writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StarKind {
    /// `DCM2_midpt_star` (vtable 0xdd8db0): the star of a MIDPOINT d node
    Midpoint,
    /// `DCM2_symmetry_star` (vtable 0xe1e4e8): the star of a SYMMETRIC d node. Refer to [`super::rigid_star`].
    Symmetry,
    /// `DCM2_pattern_star` (vtable 0xdffba0): the star of a PATTERNED d node. Refer to [`super::pattern_star`].
    Pattern,
    /// `DCM2_patt2d_star` (vtable 0xe01e18): the star of a PATTERNED_2D d node. Refer to
    /// [`super::patterns::pattern_2d`].
    Pattern2d,
    /// `DCM2_equal_relative_transform_star` (vtable 0xe13f70): the star of an EQUAL_RELATIVE_TRANSFORM d node. Refer
    /// to [`super::ert_star`].
    EqualRelativeTransform,
    /// `DCM2_tcl_star` (vtable 0xe220a8): the star of a `DCM2_t_curve_length_d_node`, with three star d nodes of the
    /// type 25 (`DCM2_tcl_star_d_node`, vtable 0xe21618) on its two t nodes and its curve. Refer to
    /// [`super::t_nodes`].
    TCurveLength,
    /// `DCM2_t_star` (vtable 0xdd81f8): the star of the t node of a bond, with three star d nodes of the type 71
    /// (`DCM2_t_star_d_node`, vtable 0xe2c678) on the curve, on the other g node of the bond, and on the t node. The
    /// originating d node is the d node of the bond (+552 holds the bond). Refer to [`super::t_nodes`].
    T,
    /// `DCM2_ted_star` (0x240 bytes, vtable 0xe257e8): the star of a t node of a `DCM2_t_equal_derivative_d_node`,
    /// with three star d nodes (`DCM2_ted_star_d_node`, vtable 0xe24d58) on the t node, on its curve, and on the
    /// scalar value g node. The originating d node is the t equal derivative d node (+552). Refer to
    /// [`super::t_nodes::TedDNodeClass`].
    Ted,
}

/// The data of a star g node: `DCM2_star_node` (0x230 bytes, constructor 0x9cce20) +528 thru +559.
#[derive(Clone, Debug)]
pub struct StarData {
    /// The class of the node
    pub kind: StarKind,
    /// The three star d nodes (+528, +536, +544): `DCM2_star_node::set_star` (0x9ccec0) writes them. The first two
    /// are the ends (`gact_node` and `goth_node` are the g nodes of their first bonds), and the third is the centre.
    pub d_nodes: [Option<Id<DNode>>; 3],
    /// The d node that made the star (`DCM2_midpt_star` +552, slot 368 `originating`, 0x599210)
    pub origin: Id<DNode>,
    /// The byte +560 of a `DCM2_ted_star`: the constructors (0xaf4140, 0xaf4180) write 1, and
    /// `DCM2_ted_star::set_aligned` (0xaf4240) writes it. The other star classes have no such byte, and the port keeps
    /// `true` for them.
    pub aligned: bool,
}

/// The slots of the g node vtable that `DCM2_midpt_star` (0xdd8db0) overrides, without the destructors: the slot, the
/// function, and its address. The base is the vtable of `DCM2_g_node` (0xe0cb18), measured in the relocations.
pub const STAR_G_OVERRIDES: &[(u16, &str, u32)] = &[
    (112, "DCM2_midpt_star::a_midstar_node", 0x59_91f0),
    (130, "DCM2_star_node::star_node", 0x59_91e0),
    (133, "DCM2_midpt_star::midpt_star", 0x59_9220),
    (165, "DCM2_star_node::resolvable", 0x9c_cd10),
    (178, "DCM2_star_node::mark_resolved", 0x9c_cdb0),
    (185, "DCM2_star_node::compute", 0x9c_cd40),
    (220, "DCM2_star_node::lc_stack_as_support", 0x67_4fc0),
    (318, "DCM2_star_node::generate_foa_data", 0x53_4220),
];

/// The slots of the primary d node vtable (0 to 331) that `DCM2_midstar_d_node` (0xdf3be0) overrides, without the
/// destructors: the slot, the function, and its address. The base is the vtable of `DCM2_d_node` (0xdb7590), measured
/// in the relocations.
pub const MIDSTAR_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (51, "DCM2_star_d_node::initialise", 0x9c_ca40),
    (58, "DCM2_star_d_node::prune", 0x9c_af90),
    (60, "DCM2_midstar_d_node::set_root_number", 0x6f_0650),
    (61, "DCM2_star_d_node::free_subgraph", 0x9c_ad50),
    (63, "DCM2_star_d_node::move_dependent", 0x9c_ada0),
    (72, "DCM2_star_d_node::originating", 0x9c_aff0),
    (93, "DCM2_star_d_node::measure_dimension", 0x9c_ad40),
    (99, "DCM2_star_d_node::numerical_resolve", 0x9c_b290),
    (100, "DCM2_star_d_node::numerical_passify_all_active", 0x9c_b360),
    (101, "DCM2_star_d_node::numerical_move_dependent", 0x6f_05c0),
    (102, "DCM2_star_d_node::numerical_move_supports", 0x9c_b130),
    (119, "DCM2_star_d_node::ok_for_last_chance_subdiag", 0x6f_05b0),
    (126, "DCM2_star_d_node::satisfied_cached", 0x79_9710),
    (127, "DCM2_star_d_node::satisfied_to_lower_res_cached", 0x79_97d0),
    (130, "DCM2_midstar_d_node::application_partner", 0x6f_0620),
    (132, "DCM2_midstar_d_node::allocate_foa_data", 0x53_e6b0),
    (147, "DCM2_star_d_node::between_rigid", 0x9c_bfe0),
    (151, "DCM2_midstar_d_node::export_name", 0x6f_0640),
    (156, "DCM2_midstar_d_node::effective_value", 0x6e_44c0),
    (185, "DCM2_star_d_node::pre_resolve_and_passify", 0x86_1720),
    (210, "DCM2_star_d_node::update_type_classes", 0x27_d0c0),
    (263, "DCM2_star_d_node::within_set", 0x9c_ba10),
    (276, "DCM2_star_d_node::constraint_solvability_state", 0x9c_b1e0),
    (277, "DCM2_star_d_node::star_partner", 0x9c_aef0),
    (278, "DCM2_star_d_node::star_partner_h", 0x9c_af40),
    (279, "DCM2_star_d_node::star_node", 0x9c_ad20),
    (281, "DCM2_star_d_node::star_third_node", 0x9c_ae90),
    (282, "DCM2_star_d_node::star_orig_gact", 0x9c_adf0),
    (283, "DCM2_star_d_node::star_orig_goth", 0x9c_ae40),
    (298, "DCM2_midstar_d_node::midstar_dimension_data", 0x6e_35e0),
    (301, "DCM2_midstar_d_node::midstar_dimension_data", 0x6e_35e0),
    (324, "DCM2_rigid_star_d_node::rigid_star_d_node", 0x9c_ad00),
    (326, "DCM2_midstar_d_node::load_into_bond", 0x68_2ed0),
    (328, "DCM2_midstar_d_node::n_angular_constraints", 0x6e_3610),
    (329, "DCM2_midstar_d_node::n_positional_constraints", 0x6e_3620),
];

/// Option 17302 and the loops of the kind 2: `collect_constraint_loops(2)` of a MIDPOINT star.
const MIDPOINT_LOOP_KIND: i32 = 2;

impl<F: Application> System<F> {
    /// Return the star g node of a star d node: `DCM2_star_d_node::star_node()` (slot 279, 0x9cad20), that is slot 130
    /// of the g node of the second bond. `None` for a d node that is not a star d node. O(1).
    #[must_use]
    pub fn star_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        let h2 = self.d_nodes[d].bonds[1];
        let g = self.bonds[h2].g_node;
        self.g_nodes[g].star.is_some().then_some(g)
    }

    /// `DCM2_midpoint_d_node::prepare_for_resolve(a1, null, null)` (slot 89, 0x6e4560). O(1).
    ///
    /// 1. The star g node: `DCM2_star_node(unknown_list, global data, globals)` (0x9cce20) with the vtable 0xdd8db0.
    ///    The g node constructor (0x5e4ee0) with no application geometry and the type 15 (`STAR_NODE`) puts the node
    ///    at the head of `unknown_list` (+56). The star constructor writes +136 (the freedoms) = 0, +144 (the
    ///    identity class) = −1, and +528 thru +551 = null. Then +552 = this, and +312 of this = the star.
    /// 2. `DCM2_g_node::initialise` (0x5fa9b0) of the star, because slot 297 of this is `midpt_star`.
    /// 3. The three star d nodes `DCM2_star_d_node(type, g, star, system_dimension_list)` (0x9cbdd0) with the vtable
    ///    0xdf3be0: `MIDSTAR_END` on g1 (the g node of the first bond), `MIDSTAR_END` on g2, and `MIDSTAR_CEN` on g3
    ///    (+320). Refer to [`Self::new_star_d_node`].
    /// 4. `set_star(d1, d2, d3)` (0x9ccec0).
    /// 5. Slot 39 (`just_constructed`, 0x412f50) of d1, d2, and d3. Then slot 51
    ///    (`DCM2_star_d_node::initialise(false, a1, false)`, 0x9cca40) of d1, d2, and d3: refer to
    ///    [`Self::initialise_star_d_node`].
    /// 6. `collect_constraint_loops(2)` (0x316130). If it is true, the original makes a `DCM2_constraint_loop` with d3.
    /// 7. `DCM2_d_node::make_passive` (0x4077b0) of this, then slot 29 (`set_status(15, 0)`).
    ///
    /// # Panics
    ///
    /// If the d node has no third point, and if `collect_constraint_loops(2)` is true (the constraint loop of the
    /// midpoint, task B.4).
    pub fn prepare_midpoint_for_resolve(&mut self, d: Id<DNode>, a1: bool) {
        let p = self.partition_of_d(d);
        let star = self.new_star_g_node(p, StarKind::Midpoint, d);
        self.d_nodes[d].star = Some(star);
        self.initialise_g_node(p, star);
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let g3 = self.d_nodes[d].extra[0].expect("a MIDPOINT d node has its third point at +320");
        let list = self.partitions[p].system_dimensions;
        let d1 = self.new_star_d_node(list, ConstraintKind::MIDSTAR_END, g1, star);
        let d2 = self.new_star_d_node(list, ConstraintKind::MIDSTAR_END, g2, star);
        let d3 = self.new_star_d_node(list, ConstraintKind::MIDSTAR_CEN, g3, star);
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = [Some(d1), Some(d2), Some(d3)];
        for x in [d1, d2, d3] {
            self.just_constructed(x);
        }
        for x in [d1, d2, d3] {
            self.initialise_star_d_node(x, a1);
        }
        assert!(
            !self.collect_constraint_loops(p, MIDPOINT_LOOP_KIND),
            "the constraint loop of midpoint_d_node::prepare_for_resolve (0x6e4560) comes with task B.4"
        );
        self.make_passive(d);
        self.set_d_status(d, 15);
    }

    /// `DCM2_star_node(unknown_list, global data, globals)` (0x9cce20) of the class `kind` in the partition `p`, with
    /// the originating d node `origin` (+552). O(1).
    ///
    /// The g node constructor (0x5e4ee0) with no application geometry and the type 15 (`STAR_NODE`) puts the node at
    /// the head of `unknown_list` (+56). The star constructor writes +136 (the freedoms) = 0, +144 (the identity class)
    /// = −1, and +528 thru +551 = null.
    pub(crate) fn new_star_g_node(&mut self, p: Id<super::Partition>, kind: StarKind, origin: Id<DNode>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::STAR_NODE, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let star = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, star, Some(unknown), None);
        let node = &mut self.g_nodes[star];
        node.freedoms = 0;
        node.identity_class = -1;
        node.star = Some(Box::new(StarData {
            kind,
            d_nodes: [None; 3],
            origin,
            aligned: true,
        }));
        star
    }

    /// `DCM2_star_d_node(type, g, star, list)` (0x9cbdd0): the d node constructor (0x405980) with no dimension, no
    /// application pointer, and no equal size, and the vtable of the subclass. O(1).
    ///
    /// The first bond goes to the head of the bond list of `g`, and the second bond to the head of the bond list of
    /// `star`. The d node goes to the head of `list`, and it takes the next number of the d node counter (manager
    /// globals +40). `make_dimension_data` (0x405700) with no dimension and no application pointer makes the data of
    /// `DCM2_encode_help_points(null, null, type, g, null)`, which is 0 because the star is not a geometry.
    pub fn new_star_d_node(
        &mut self,
        list: Id<NodeList<DNode>>,
        kind: ConstraintKind,
        g: Id<GNode>,
        star: Id<GNode>,
    ) -> Id<DNode> {
        let data = DimensionData::new(kind, false, 0.0, 0, None, None);
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        let d = self.d_nodes.next_id();
        let h1 = self.new_bond(d, g);
        let h2 = self.new_bond(d, star);
        self.bonds[h1].pair = Some(h2);
        self.bonds[h2].pair = Some(h1);
        let inserted = self.d_nodes.insert(DNode {
            links: Links::default(),
            app: AppPtr::NULL,
            data,
            bonds: [h1, h2],
            kind,
            rows: 0,
            creation_number,
            s_status: [16; 3],
            help_point_class: 0,
            properties: -1,
            flags: 0,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            number: 0,
            walk: false,
            circle_roots: [0, 0],
            changed: super::changes::NO_CHANGE,
            unusable: false,
            depends_on_inequality: false,
            stored_status: [16; 2],
            no_status: false,
            extra: [None, None],
            internal: None,
            star: None,
            equal: None,
            directed_class: None,
            normal: None,
            equal_derivative: None,
            t_d: None,
            app_equal_t: None,
            ted: None,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        self.take_handle(super::delete::d_handle(d));
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        d
    }

    /// `DCM2_star_d_node::initialise(a1, a2, a3)` (slot 51, 0x9cca40) with `(false, a2, false)`. O(1).
    ///
    /// 1. The old dimension data goes (slot 3 of the data, then `set_dimension_data(null)`).
    /// 2. A new `DCM2_dimension(type, 0.0, r)` with r = bit 0 of +232 of the d node that made the star (slot 368 of the
    ///    star, `originating`), and a new `DCM2_dimension_data(globals, null, dimension, type, G, null, 0)`. G is the
    ///    geometry of the first bond if its type bit has a bit of 0xF047F. The type has no value.
    /// 3. `DCM2_dimension_data::initialise(true, g2 byte +138)`: the open step of the base `initialise_d_node`.
    /// 4. Slot 158 (`set_n_constraints`, 0x4028c0): 1 row for the types 47 and 48.
    /// 5. `DCM2_d_node::initialise(a1, a2, a3)` (0x414740): the port of the base, `initialise_d_node`. Slot 60 of a
    ///    `DCM2_midstar_d_node` (0x6f0650) does nothing, thus the activate writes no root. With `a2`, slot 210
    ///    (`DCM2_star_d_node::update_type_classes`, 0x27d0c0) acts only if `modify_type_classes` is true, which is not
    ///    so (refer to `System::initialise_g_node`).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node.
    pub fn initialise_star_d_node(&mut self, d: Id<DNode>, a2: bool) {
        let _ = a2;
        let star = self
            .star_of_d(d)
            .expect("a star d node has its star at its second bond");
        let data = self.g_nodes[star].star.as_ref().expect("the star has its data");
        // `DCM2_ted_star::originating` (0xaf40c0) gives the first star d node (+528) while +552 is null, and
        // `make_ted_star` (0xaf5530) runs this initialise before its caller writes +552.
        let origin = match (data.kind, data.d_nodes[0]) {
            (StarKind::Ted, Some(first)) => first,
            _ => data.origin,
        };
        let rigidity = i32::from(self.d_nodes[origin].rigid);
        let kind = self.d_nodes[d].kind;
        self.d_nodes[d].data = DimensionData::new(kind, false, 0.0, rigidity, None, None);
        self.set_n_constraints(d);
        self.initialise_d_node(d);
    }

    /// `DCM2_g_node::erase` (slot 21, 0x5fb5b0) of a star g node: slot 37 (`DCM2_g_node::clean_up`, 0x5fb440) in step 5
    /// of `clean_up_nodes` erases it, because `system(true)` is true. O(1).
    ///
    /// Step 2 of `clean_up_nodes` (`erase_system_dimensions`) erased the three star d nodes first, thus the bond list
    /// is empty. The geometry is internal, thus no `erased_node` callback occurs. The node, its bond list, and its
    /// geometry go.
    ///
    /// Slot 21 of an equal relative transform star is `DCM2_equal_relative_transform_star::erase` (0x94b950): if the
    /// d node at +560 is not null, its star (+320) becomes null. Then the base erase runs. The other star classes use
    /// the base erase (the relocations of the vtables 0xdd8db0, 0xe1e4e8, 0xdffba0, and 0xe01e18).
    ///
    /// # Panics
    ///
    /// If the star g node has a bond.
    pub fn erase_star_g_node(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a star g node with a bond (0x5fb5b0) comes with task B.4"
        );
        if let Some(data) = self.g_nodes[g].star.as_deref()
            && data.kind == StarKind::EqualRelativeTransform
            && let Some(origin) = self.equal_relative_transforms.get_mut(&data.origin)
        {
            origin.star = None;
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the star g node is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }

    /// `DCM2_d_node::satisfied(1, 0, 0)` (slot 107, 0x40f150) of a star d node of a midpoint (the types 47 and 48).
    /// O(1).
    ///
    /// The equal derivative handler (+288) is null. If slot 122 (`is_a_minimum`) is not the base function and gives
    /// `true`, the result is `true` at once (decompiled line 324). For the types 47 and 48 the three geometries are
    /// slot 282 (`star_orig_gact`, 0x9cadf0), slot 283 (`star_orig_goth`, 0x9cae40), and
    /// slot 281 (`star_third_node`, 0x9cae90): the g nodes of the first bonds of the three star d nodes. Then
    /// `DCM2_geometries_midpoint` ([`crate::measure::geometries::geometries_midpoint`]) with the linear resolution
    /// (manager globals +88). The function reads the values with slot 169 (`value(true)`), thus in the present view. The
    /// result is the same for the three star d nodes of one star.
    ///
    /// Before that, the original applies the identity transform to the geometry of the first end
    /// (`DCM2_geometry::transform`, decompiled line 291). Interpretation: the identity does not change the value. The
    /// reads of the roots (slot 11 of the data) and of slot 95 (`solved_value`) have no side effect.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a midpoint.
    #[must_use]
    pub fn midstar_satisfied(&self, d: Id<DNode>) -> bool {
        assert!(
            matches!(self.d_nodes[d].kind.0, 47 | 48),
            "satisfied (0x40f150) of a star d node that is not of the types 47 and 48 comes with task B.4 (the type {})",
            self.d_nodes[d].kind.0
        );
        if self.is_a_minimum(d) {
            return true;
        }
        let star = self
            .star_of_d(d)
            .expect("a star d node has its star at its second bond");
        let ends = self.g_nodes[star]
            .star
            .as_ref()
            .expect("the star has its data")
            .d_nodes
            .map(|x| self.bonds[self.d_nodes[x.expect("the star has three d nodes")].bonds[0]].g_node);
        let [a, b, c] = ends.map(|g| self.bond_geometry(g));
        let view = self.bond_globals().view;
        crate::measure::geometries::geometries_midpoint(&a, &b, &c, self.globals.resolutions.linear, &view)
    }
}

/// `DCM2_geometries_midpoint(a, b, c, L)` (0x5c3410): `true` if the point `c` is at the midpoint of `a` and `b`. O(1).
///
/// The types (+24) of `a` and `b` must be equal. For two points: `2L > | |a − c| − |b − c| |`, the perpendicular
/// bisector. For two lines: `L > |d(c, a) − d(c, b)|` with `DCM2_gm_distance_to_point`, the two angle bisectors. The
/// other types give `false`. The compares are `comisd` with `seta`, thus a NaN gives `false`.
///
/// # Panics
///
/// If `c` is not a point.
#[must_use]
pub fn geometries_midpoint(
    (kind_a, a): (GeometryKind, crate::model::geometry::GeometryValue),
    (kind_b, b): (GeometryKind, crate::model::geometry::GeometryValue),
    c: crate::model::geometry::GeometryValue,
    linear: f64,
) -> bool {
    use super::partition::measures::distance_to_point;
    use crate::model::geometry::GeometryValue;
    if kind_a != kind_b {
        return false;
    }
    let GeometryValue::Point { position: p } = c else {
        panic!("the third geometry of DCM2_geometries_midpoint (0x5c3410) is a point");
    };
    match (a, b) {
        (GeometryValue::Point { position: pa }, GeometryValue::Point { position: pb }) if kind_a.0 == 0 => {
            let la = (pa - p).length();
            linear + linear > (la - (pb - p).length()).abs()
        }
        (GeometryValue::Line { .. }, GeometryValue::Line { .. }) if kind_a.0 == 1 => {
            let da = distance_to_point(p, a).expect("a line has a distance");
            linear > (da - distance_to_point(p, b).expect("a line has a distance")).abs()
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 and 2, the point 3, and a MIDPOINT d node of the three.
    pub(super) fn midpoint() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([4.0, 1.0]));
        s.app.shapes.insert(3, Shape::Point([1.0, 2.0]));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        (s, g, d)
    }

    #[test]
    fn the_midpoint_star_has_three_star_d_nodes_and_the_midpoint_becomes_passive() {
        let (mut s, g, d) = midpoint();
        let p = s.partition_of_d(d);
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let data = s.g_nodes[star].star.clone().expect("the star has its data");
        assert_eq!((data.kind, data.origin), (StarKind::Midpoint, d));
        let ds: Vec<_> = data.d_nodes.iter().map(|x| x.expect("three star d nodes")).collect();
        let kinds: Vec<_> = ds.iter().map(|&x| s.d_nodes[x].kind).collect();
        assert_eq!(
            kinds,
            [
                ConstraintKind::MIDSTAR_END,
                ConstraintKind::MIDSTAR_END,
                ConstraintKind::MIDSTAR_CEN
            ]
        );
        let ends: Vec<_> = ds.iter().map(|&x| s.bonds[s.d_nodes[x].bonds[0]].g_node).collect();
        assert_eq!(ends, g);
        assert!(
            ds.iter()
                .all(|&x| s.star_of_d(x) == Some(star) && s.d_nodes[x].rows == 1)
        );
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions);
        assert_eq!(system, [ds[2], ds[1], ds[0]], "each new d node goes to the head");
        assert_eq!(
            nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown).first(),
            Some(&star)
        );
        assert_eq!((s.g_nodes[star].freedoms, s.g_nodes[star].identity_class), (0, -1));
        let [h1, h2] = s.d_nodes[d].bonds;
        assert!(s.bonds[h1].passive && s.bonds[h2].passive);
        assert_eq!(s.star_of_d(d), None, "the midpoint is not a star d node");
    }

    #[test]
    fn the_midpoint_test_takes_the_bisectors_of_two_points_and_of_two_lines() {
        use crate::model::geometry::GeometryValue;
        use d3u::geom::Vec2;
        let point = |x, y| {
            (
                GeometryKind::POINT,
                GeometryValue::Point {
                    position: Vec2::new(x, y),
                },
            )
        };
        let line = |dx, dy| {
            (
                GeometryKind::LINE,
                GeometryValue::Line {
                    point: Vec2::ZERO,
                    direction: Vec2::new(dx, dy),
                },
            )
        };
        let c = |x, y| GeometryValue::Point {
            position: Vec2::new(x, y),
        };
        assert!(geometries_midpoint(
            point(0.0, 0.0),
            point(4.0, 0.0),
            c(2.0, 5.0),
            1.0e-8
        ));
        assert!(!geometries_midpoint(
            point(0.0, 0.0),
            point(4.0, 1.0),
            c(1.0, 2.0),
            1.0e-8
        ));
        assert!(geometries_midpoint(line(1.0, 0.0), line(0.0, 1.0), c(3.0, 3.0), 1.0e-8));
        assert!(!geometries_midpoint(
            line(1.0, 0.0),
            line(0.6, 0.8),
            c(2.0, 0.5),
            1.0e-8
        ));
        assert!(!geometries_midpoint(
            point(0.0, 0.0),
            line(1.0, 0.0),
            c(0.0, 0.0),
            1.0e-8
        ));
    }

    #[test]
    fn the_star_d_nodes_of_the_scenario_are_not_satisfied() {
        let (mut s, _, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let ds = s.g_nodes[star].star.as_ref().expect("the star has its data").d_nodes;
        assert!(ds.iter().all(|x| !s.midstar_satisfied(x.expect("three star d nodes"))));
        // Slot 122 (`is_a_minimum`, decompiled line 324) gives `true` at once.
        let first = ds[0].expect("three star d nodes");
        s.minimum_d_nodes.insert(first);
        assert!(s.midstar_satisfied(first));
    }

    #[test]
    fn the_balance_counts_the_three_star_d_nodes_and_the_row_of_the_centre() {
        let (mut s, _, d) = midpoint();
        let p = s.partition_of_d(d);
        s.prepare_midpoint_for_resolve(d, true);
        s.count_constraints(p);
        let info = s.partitions[p].balance_info;
        assert_eq!((info.constraints, info.rows), (3, 1));
    }

    #[test]
    fn the_loader_of_a_star_d_node_uses_its_override() {
        let (mut s, _, d) = midpoint();
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let d1 = s.g_nodes[star].star.as_ref().expect("the star has its data").d_nodes[0];
        let h = s.d_nodes[d1.expect("three star d nodes")].bonds[0];
        let (b, ok) = s.load_into_bond(h, false);
        assert!(ok && b.order, "the end of d1 is gact");
        assert_eq!(b.kind, ConstraintKind::MIDSTAR_END);
        assert_eq!(b.midstar_dimension, Some(s.d_nodes[d].data));
    }

    #[test]
    fn clean_up_nodes_erases_the_star_and_keeps_the_application_nodes() {
        let (mut s, g, d) = midpoint();
        let p = s.partition_of_d(d);
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        s.clean_up_nodes(p);
        assert!(s.g_nodes.get(star).is_none(), "the star g node is gone");
        assert_eq!(s.d_nodes[d].star, None);
        assert!(nodes_of(&s.d_nodes, &s.d_lists, s.partitions[p].system_dimensions).is_empty());
        let mut unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        unknown.sort_by_key(|x| g.iter().position(|y| y == x));
        assert_eq!(unknown, g);
    }

    #[test]
    fn the_table_of_the_midstar_d_node_has_the_loader_and_no_activate() {
        assert!(
            MIDSTAR_D_OVERRIDES
                .windows(2)
                .all(|w| w[0].0 < w[1].0 || w[0].2 == w[1].2)
        );
        assert!(MIDSTAR_D_OVERRIDES.iter().any(|o| o.0 == 326 && o.2 == 0x68_2ed0));
        assert!(!MIDSTAR_D_OVERRIDES.iter().any(|o| o.0 == 52));
        assert!(STAR_G_OVERRIDES.iter().any(|o| o.0 == 185 && o.2 == 0x9c_cd40));
    }
}
