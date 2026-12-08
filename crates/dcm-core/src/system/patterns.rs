//! The entries of patterns, relative transforms, and copies: the pattern nodes, the 2D pattern nodes, the relative
//! transform nodes, and the copy nodes (notes section 47, from 47.9).
//!
//! A linear pattern node (`DCM2_linear_pattern_node`, 0x228 bytes, vtable 0xdfe3f8) and a circular pattern node
//! (`DCM2_circular_pattern_node`, 0x240 bytes, vtable 0xdfefc0) are g nodes with a pattern geometry
//! (`DCM2_linear_pattern` of the type 16, `DCM2_circular_pattern` of the type 17). The port keeps the data of the node
//! in [`GNode::pattern`] and the data of the geometry in [`Geometry::pattern`]. A PATTERNED (16) d node
//! (`DCM2_patterned_d_node`) has the pattern node as its third geometry. The port keeps its data in
//! `System::patterned`.
//!
//! The 2D patterns are in [`pattern_2d`], the copies are in [`super::copy`], and the relative transforms are in
//! [`super::relative_transform`]. The artificially fixed nodes of the 2D patterns are in the module
//! `artificially_fixed`.

mod artificially_fixed;
pub(crate) mod circular;
mod diamonds;
mod equal_radius;
mod grid;
mod identical;
mod identical_patterns;
mod implies_coincident;
pub mod pattern_2d;
mod pattern_2d_solve;
mod pattern_2d_star;
mod pattern_2d_value;
mod patterned_sets;
mod pre_resolve_2d;
mod prune_guards;
mod simplify_2d;
mod slots;
mod solve;
mod symmetry_implies_pattern;
mod transfer;
mod tree;
mod value;

pub use circular::{CircularValueArgs, cpattern_value_from_p, map_into_range};
pub(crate) use identical::internal_freedoms_can_be_merged;
pub use pattern_2d::{Pattern2dData, Pattern2dGeometry, Patterned2dD};
pub use pattern_2d_star::PATTERN_2D_STAR_D;
pub use slots::{PATTERN_NODE_G_SLOTS, PatternNodeSlot};
pub use transfer::{INT_PATT_VAL_R_OVERRIDES, IntPattVal};
pub(crate) use tree::{PatternTree, only_circles, only_points, points_and_lines};
pub use value::{best_pattern_init, lpattern_value};

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{DNode, GNode, Geometry};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};

/// The slots of the primary vtable of `DCM2_patterned_d_node` (0xe03f78) that differ from the base vtable
/// `DCM2_d_node` (0xdb7590), measured in the relocations of `.data.rel.ro`. Each row gives the slot, the function, and
/// its address. The slots 21 (`DCM2_d_node::erase`) and 258 (`DCM2_d_node::set_alignment`) have the base functions.
/// `System::stop_at_patterned_override` reads the table.
pub const PATTERNED_D_OVERRIDES: &[(u16, &str, u32)] = &[
    (37, "DCM2_patterned_d_node::clean_up", 0x7b_d940),
    (42, "DCM2_patterned_d_node::compute_output_status", 0x7b_df70),
    (43, "DCM2_patterned_d_node::set_output_status", 0x7b_d960),
    (52, "DCM2_patterned_d_node::activate", 0x7b_da10),
    (89, "DCM2_patterned_d_node::prepare_for_resolve", 0x7b_da80),
    (133, "DCM2_patterned_d_node::construct_and_store", 0x53_ee90),
    (146, "DCM2_patterned_d_node::application_between_rigid", 0x6f_a1a0),
    (174, "DCM2_patterned_d_node::third_gnode", 0x7b_d840),
    (184, "DCM2_patterned_d_node::is_positive_pp_aligned", 0x85_bf90),
    (219, "DCM2_patterned_d_node::patterned_d_node", 0x7b_ee60),
    (280, "DCM2_patterned_d_node::rigid_star_node", 0x7b_d820),
    (284, "DCM2_patterned_d_node::null_star_pointer", 0x7b_ee50),
    (285, "DCM2_patterned_d_node::construction_star_node", 0x7b_d830),
    (290, "DCM2_patterned_d_node::pattern_node", 0x6f_e570),
    (291, "DCM2_patterned_d_node::pattern_star", 0x3b_ea90),
    (292, "DCM2_patterned_d_node::pattern_multiplier", 0x7b_d850),
    (293, "DCM2_patterned_d_node::pattern_multiplier", 0x7b_e040),
    (294, "DCM2_patterned_d_node::pin_multiplier", 0x7b_eea0),
    (307, "DCM2_patterned_d_node::get_g", 0x28_9cc0),
];

/// The data of a pattern geometry: `DCM2_pattern` (the base of `DCM2_linear_pattern`, 0x1A8 bytes, and of
/// `DCM2_circular_pattern`, 0x1B8 bytes). The constructors are 0x5bdbd0 (linear) and 0x5be3e0 (circular).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PatternGeometry {
    /// The value of the pattern (+392): the step. `DCM2_pattern::pattern_value` (slot 86, 0x5b8bb0) reads it. The
    /// constructors write 0.0.
    pub value: f64,
    /// The application supplies the value (+400): `app_supplies_value` (slot 105, 0x34bf00). The geometry read writes
    /// 1 if `pattern_start_value` gives 1 (specified). The constructors write 0.
    pub app_supplies: bool,
    /// The integer +404. The constructors write 0.
    pub int_404: i32,
    /// The axis (+408): the direction of the reference line for a linear pattern, or the centre of the reference
    /// point or circle for a circular pattern. The constructors copy the vector argument.
    pub axis: Vec2,
    /// The integer +424 of a circular pattern. The constructor writes 1. A linear pattern has no such field, and the
    /// port keeps 0 for it.
    pub int_424: i32,
    /// The two bytes +428 of a circular pattern. The constructor writes 0.
    pub word_428: u16,
    /// The qword +432 of a circular pattern. The constructor writes 0.
    pub qword_432: u64,
}

impl PatternGeometry {
    /// The fields of a new `DCM2_linear_pattern` (0x5bdbd0) with the direction `direction`.
    #[must_use]
    pub const fn linear(direction: Vec2) -> Self {
        Self {
            value: 0.0,
            app_supplies: false,
            int_404: 0,
            axis: direction,
            int_424: 0,
            word_428: 0,
            qword_432: 0,
        }
    }

    /// The fields of a new `DCM2_circular_pattern` (0x5be3e0) with the centre `centre`.
    #[must_use]
    pub const fn circular(centre: Vec2) -> Self {
        Self {
            int_424: 1,
            ..Self::linear(centre)
        }
    }
}

/// The data of a pattern node: `DCM2_pattern_node` (+528 thru +575). `DCM2_make_pattern_node` (0x7a0020) writes the
/// reference and zero into each other field.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PatternData {
    /// The reference g node (+528): `pattern_reference` (slot 369, 0x34bf30)
    pub reference: Id<GNode>,
    /// The byte +536
    pub byte_536: bool,
    /// The integer +540 of a circular node
    pub int_540: i32,
    /// The two bytes +544 of a circular node, or the low part of the qword +544 of a linear node
    pub word_544: u64,
    /// The qword +552 of a circular node
    pub qword_552: u64,
    /// The 16 bytes +560 of a circular node. The port keeps the d node at +568 in [`Self::concentric`], thus only the
    /// first qword is in use.
    pub bytes_560: [u64; 2],
    /// The internal CONCENTRIC of a circular node (+568): the initialise (0x79f910) writes it.
    pub concentric: Option<Id<DNode>>,
}

/// The data of a `DCM2_patterned_d_node` (PATTERNED, 16, 0x160 bytes, constructor 0x7be650, vtable 0xe03f78) and of
/// its `DCM2_patterned_dimension_data` (constructor 0x387800).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PatternedD {
    /// The pattern node (+312): `pattern_node` (slot 290)
    pub pattern: Id<GNode>,
    /// The four qwords +320 thru +343. The constructor writes 0.
    pub qwords_320: [u64; 4],
    /// The multiplier of the dimension data (+144): `pattern_multiplier` (0x3801e0) gives it
    pub multiplier: i32,
    /// `is_circular_pattern` (+148 of the dimension data): the constructor of the d node writes 1 if the pattern
    /// geometry has the type 17
    pub circular: bool,
    /// The pattern winding root (+152 of the dimension data). The constructor writes 0.
    pub winding_root: i32,
    /// The multiplier of the internal `DCM2_patterned_dimension` (+136 of the dimension data, its +28): slot 27
    /// (`pattern_multiplier`, 0x37f8e0) gives it, and `update_cache` (0x385c00) reads it with no callback.
    /// `make_pattern_constraint` (0x7a4d00) makes such a dimension. `None` for a d node of the application.
    pub internal_multiplier: Option<i32>,
}

impl<F: Application> System<F> {
    /// `DCM_add_pattern(ds, ap, g)` (0x39a8a0): a linear or a circular pattern of the reference `g`. The manager
    /// function `DCM2_idim_sys_manager::add_pattern` (0x690020) calls the partition function
    /// `DCM2_idimension_system::add_pattern` (0x640fb0) of the partition of `g`, then deletes the two checkers.
    ///
    /// Slot 7 (`allowed_to_add_v`) and slot 29 (`new_g_node`) of the manager are the base functions. A null `g` is not
    /// possible in the port. With the callbacks of COMSOL, the add makes no callback: the geometry read of the pattern
    /// calls `pattern_start_value`, which COMSOL does not register. O(1) plus the reset of the partition.
    ///
    /// # Panics
    ///
    /// For a reference that is not a point, a line, or a circle: the original gives a null node for some types and
    /// then calls slot 154 with it, and the curves come with task B.3.
    pub fn add_pattern(&mut self, ap: AppPtr, g: Id<GNode>) -> Option<Id<GNode>> {
        let p = self.partition_of(g);
        let node = self.add_pattern_to_partition(p, ap, g);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        Some(node)
    }

    /// The partition function `DCM2_idimension_system::add_pattern(ap, g)` (0x640fb0): `reset(true)`,
    /// [`Self::make_pattern_node`], slot 154 of `g` (`add_application_g_node`, 0x5e7270) with the new node, and slot
    /// 45 of the new node (`update_cache(true, true, true, 0)`).
    fn add_pattern_to_partition(&mut self, p: Id<Partition>, ap: AppPtr, g: Id<GNode>) -> Id<GNode> {
        self.reset_partition(p, true);
        let node = self.make_pattern_node(p, ap, g);
        self.g_nodes[g].app_g_nodes.push(node);
        self.update_pattern_cache(node, true);
        node
    }

    /// `DCM2_make_pattern_node(ap, g, list)` (0x7a0020): the pattern node of the reference `g` in the list `unknown`
    /// (+56) of the partition `p`. O(1).
    ///
    /// - A line (the type mask 0x72 also has the curves 4, 5, and 6): a `DCM2_linear_pattern` with slot 172 of the
    ///   reference geometry (`direction(true, true)`), and a `DCM2_linear_pattern_node`.
    /// - A point or a circle (the mask 0x1005 also has the type 12): a `DCM2_circular_pattern` with slot 169
    ///   (`value(true)`), and a `DCM2_circular_pattern_node`.
    ///
    /// The geometry constructor gets the last argument 0, thus the geometry is an application geometry (+32 = 1) with
    /// the pointer `ap`. The g node constructor (0x5e4ee0) with this geometry calls `set_creation_number` and
    /// `set_degrees_of_freedom` (`make_geometry_data` 0x5e4750). Then the node gets the reference (+528) and zero in
    /// each other field.
    ///
    /// # Panics
    ///
    /// For each other type: the original gives null, and `add_pattern` calls slot 154 with null.
    fn make_pattern_node(&mut self, p: Id<Partition>, ap: AppPtr, g: Id<GNode>) -> Id<GNode> {
        let reference = self.geometry(g).kind;
        let view = self.bond_globals().view;
        let (kind, data) = match reference {
            GeometryKind::LINE => {
                let direction = self.bond_geometry(g).direction(&view);
                (GeometryKind::LINEAR_PATTERN, PatternGeometry::linear(direction))
            }
            GeometryKind::POINT | GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
                let centre = self.bond_geometry(g).value(&view);
                (GeometryKind::CIRCULAR_PATTERN, PatternGeometry::circular(centre))
            }
            other => panic!(
                "DCM2_make_pattern_node (0x7a0020) of a reference of the type {other} gives null, and add_pattern \
                 (0x640fb0) calls slot 154 with it: the curves come with task B.3"
            ),
        };
        let mut geometry = Geometry::new(kind, ap, false);
        geometry.pattern = Some(data);
        self.insert_pattern_node(p, geometry, g)
    }

    /// The constructor of a pattern node (`DCM2_linear_pattern_node`, 0x7a0980, or `DCM2_circular_pattern_node`) with
    /// the pattern geometry `geometry` and the reference `reference`. O(1).
    ///
    /// The g node constructor (0x5e4ee0) puts the node at the head of the list `unknown` (+56) of the partition `p`,
    /// and calls `set_creation_number` and `set_degrees_of_freedom` (`make_geometry_data` 0x5e4750). Then the node
    /// gets the reference (+528) and zero in each other field: +536 = 0 and the 2D pattern node +544 = null.
    pub(crate) fn insert_pattern_node(
        &mut self,
        p: Id<Partition>,
        geometry: Geometry,
        reference: Id<GNode>,
    ) -> Id<GNode> {
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        self.g_nodes[node].pattern = Some(Box::new(PatternData {
            reference,
            byte_536: false,
            int_540: 0,
            word_544: 0,
            qword_552: 0,
            bytes_560: [0, 0],
            concentric: None,
        }));
        node
    }

    /// Slot 45 of a pattern node: `DCM2_pattern_node::update_cache(a1, a2, all, opts)` (0x79dc60), or
    /// `DCM2_circular_pattern_node::update_cache` (0x79f130). O(1).
    ///
    /// The cache status of the partition becomes 2. Then slot 175 of the geometry (`DCM2_pattern::update_cached_value`,
    /// 0x5b15c0) reads the start value: for an application geometry, `pattern_start_value` (frustum slot 122). The
    /// answer 1 (specified) writes the value (+392) and sets `app_supplies` (+400, slot 106
    /// `pattern_set_app_supplies_value`). Slot 320 with the manager value +352 has no effect, as for the plain g node.
    /// The circular node then calls `init_sense(1, false)` (0x5be600) if the application supplies the value.
    ///
    /// # Panics
    ///
    /// If `node` is not a pattern node.
    pub(crate) fn update_pattern_cache(&mut self, node: Id<GNode>, all: bool) {
        let _ = all;
        self.update_cache_status(2);
        let geometry = self.geometry(node);
        let (kind, app, internal) = (geometry.kind, geometry.app, geometry.internal);
        assert!(
            geometry.pattern.is_some(),
            "update_cache (0x79dc60) of the g node {node:?}, which is not a pattern node"
        );
        if !internal {
            let (code, value) = self.app.pattern_start_value(app);
            if code.0 != 0 {
                let data = self.geometry_mut(node).pattern.as_mut().expect("a pattern geometry");
                data.app_supplies = true;
                data.value = value;
            }
        }
        let supplies = self.geometry(node).pattern.is_some_and(|data| data.app_supplies);
        if kind == GeometryKind::CIRCULAR_PATTERN && supplies {
            self.init_sense(node, 1, false);
        }
    }

    /// The g nodes that the flood fill of `partition()` adds for the patterns of `g`. O(k) in the pattern nodes of `g`.
    ///
    /// - `DCM2_g_node_data::associated` (0x6a8cc0) adds the g nodes of the origins (g node +240,
    ///   `DCM2_g_node_origins::gnode`): the pattern nodes of a reference ([`GNode::app_g_nodes`]).
    /// - `DCM2_pattern_node::associated` (slot 163, 0x6a9120) runs the function of the node data, then adds the
    ///   reference (+528).
    /// - `DCM2_patt2d_g_node::associated` (slot 163, 0x7a5ae0) runs the function of the node data, then adds the two
    ///   references (+528, +536).
    #[must_use]
    pub(crate) fn pattern_associated(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let node = &self.g_nodes[g];
        let mut list = node.app_g_nodes.clone();
        if let Some(data) = &node.pattern {
            list.push(data.reference);
        }
        if let Some(data) = &node.pattern_2d {
            list.extend(data.references);
        }
        list
    }

    /// The stop of a ported function of the base class `DCM2_d_node` (slot `slot`) for a patterned d node, with the
    /// table [`PATTERNED_D_OVERRIDES`]. `stop_at_override` calls it. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `d` is a patterned d node and its class overrides `slot`. The message gives the function and its address.
    pub(crate) fn stop_at_patterned_override(&self, d: Id<DNode>, slot: u16) {
        if !self.patterned.contains_key(&d) {
            return;
        }
        if let Some(&(_, name, address)) = PATTERNED_D_OVERRIDES.iter().find(|row| row.0 == slot) {
            panic!("{name} ({address:#x}, slot {slot} of a patterned d node) comes with task B.4");
        }
    }

    /// Return the pattern data of a patterned d node, or `None` for each other d node. O(1).
    #[must_use]
    pub fn patterned_d(&self, d: Id<DNode>) -> Option<&PatternedD> {
        self.patterned.get(&d)
    }

    /// The part of the constructor `DCM2_patterned_d_node(null, g1, g2, pattern, list, ad, a7)` (0x7be650) after the
    /// constructor of `DCM2_three_way_d_node` (0x40de40), which is [`Self::new_d_node`] and the hx node of the pattern
    /// node. O(1).
    ///
    /// The d node gets the pattern node (+312) and zero in the qwords +320 thru +343. Then `set_n_constraints`, and the
    /// byte +148 of the dimension data (`is_circular_pattern`) gets 1 for a circular pattern. The dimension data of the
    /// type 16 is a `DCM2_patterned_dimension_data` (0x387800): its multiplier (+144) and its winding root (+152) are
    /// 0, because the dimension object (+136) is null.
    pub(crate) fn init_patterned_d_node(&mut self, d: Id<DNode>, pattern: Id<GNode>) {
        let circular = self.geometry(pattern).kind == GeometryKind::CIRCULAR_PATTERN;
        self.patterned.insert(
            d,
            PatternedD {
                pattern,
                qwords_320: [0; 4],
                multiplier: 0,
                circular,
                winding_root: 0,
                internal_multiplier: None,
            },
        );
        self.set_n_constraints(d);
    }

    /// The first step of `DCM2_patterned_dimension_data::update_cache(true)` (0x385c00): the multiplier (+144). O(1).
    ///
    /// With an internal dimension object (+136, [`PatternedD::internal_multiplier`]), the multiplier is its slot 27
    /// with no callback. Else the callback `pattern_multiplier(d, g1, g2)` (frustum slot 35) gives it, with the
    /// application pointers of the dimension and of the geometries of the two ends.
    ///
    /// The caller runs the base refresh of the dimension data (`DCM2_dimension_data::update_cache`) after this step.
    ///
    /// # Panics
    ///
    /// If `d` is not a patterned d node. A null application pointer of the dimension (+24) with no dimension object
    /// is not possible: `add_d` gives the pointer, and `make_pattern_constraint` gives the object.
    pub(crate) fn update_pattern_multiplier(&mut self, d: Id<DNode>) {
        let internal = self
            .patterned
            .get(&d)
            .unwrap_or_else(|| panic!("the d node {d:?} is not a patterned d node"))
            .internal_multiplier;
        if let Some(multiplier) = internal {
            if let Some(data) = self.patterned.get_mut(&d) {
                data.multiplier = multiplier;
            }
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let ad = self.d_nodes[d].app;
        let g1 = self.geometry(self.bonds[h1].g_node).app;
        let g2 = self.geometry(self.bonds[h2].g_node).app;
        let multiplier = self.app.pattern_multiplier(ad, g1, g2);
        if let Some(data) = self.patterned.get_mut(&d) {
            data.multiplier = multiplier;
        }
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::PatternGeometry;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1, the points 2 and 3, the point 4 at (1, 2), the pattern pointer 10, the patterned
    /// dimension 20 with the multiplier 2, and the step 21.
    fn system() -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [0.6, 0.8]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.shapes.insert(4, Shape::Point([1.0, 2.0]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.dimensions.insert(21, (DType::PatternValue, 1.5));
        s.app.multipliers.insert(20, 2);
        s
    }

    #[test]
    fn a_new_pattern_geometry_has_its_axis_and_zero_values() {
        let linear = PatternGeometry::linear(Vec2::new(1.0, 0.0));
        assert_eq!(
            (linear.value, linear.int_424, linear.axis),
            (0.0, 0, Vec2::new(1.0, 0.0))
        );
        let circular = PatternGeometry::circular(Vec2::new(1.0, 2.0));
        assert_eq!((circular.int_424, circular.axis), (1, Vec2::new(1.0, 2.0)));
        assert!(!circular.app_supplies);
    }

    #[test]
    fn a_line_gives_a_linear_pattern_node_with_its_direction_and_a_number() {
        let mut s = system();
        let line = s.add_g(AppPtr::from_addr(1)).expect("the line");
        let _ = s.app.take_log();
        let node = s.add_pattern(AppPtr::from_addr(10), line).expect("a linear pattern");
        assert!(s.app.take_log().is_empty(), "no callback with the default start value");
        let geometry = s.geometry(node);
        assert_eq!(geometry.kind, GeometryKind::LINEAR_PATTERN);
        assert!(!geometry.internal, "an application geometry");
        assert_eq!(geometry.creation_number, 2, "the next number after the line");
        let data = geometry.pattern.expect("the pattern data");
        assert_eq!(data.axis, Vec2::new(0.6, 0.8));
        assert_eq!(s.g_nodes[node].pattern.as_ref().map(|data| data.reference), Some(line));
        assert_eq!(s.g_nodes[line].app_g_nodes, vec![node]);
        assert_eq!(s.partition_of(node), s.main);
        assert_eq!(s.g_nodes[node].freedoms, 2);
    }

    #[test]
    fn a_point_gives_a_circular_pattern_node_with_its_centre() {
        let mut s = system();
        let point = s.add_g(AppPtr::from_addr(4)).expect("the point");
        let node = s.add_pattern(AppPtr::from_addr(10), point).expect("a circular pattern");
        let geometry = s.geometry(node);
        assert_eq!(geometry.kind, GeometryKind::CIRCULAR_PATTERN);
        assert_eq!(geometry.pattern.map(|data| data.axis), Some(Vec2::new(1.0, 2.0)));
        assert_eq!(s.g_nodes[node].freedoms, 3);
    }

    #[test]
    fn the_cache_update_keeps_the_value_with_the_default_start_value() {
        let mut s = system();
        let line = s.add_g(AppPtr::from_addr(1)).expect("the line");
        let node = s.add_pattern(AppPtr::from_addr(10), line).expect("a linear pattern");
        s.geometry_mut(node).pattern.as_mut().expect("the pattern data").value = 2.5;
        s.update_g_cache(node, true, 0);
        let data = s.geometry(node).pattern.expect("the pattern data");
        assert_eq!((data.value, data.app_supplies), (2.5, false));
        assert_eq!(s.globals.cache_status, 2);
    }

    #[test]
    fn a_patterned_dimension_reads_its_multiplier_and_has_the_pattern_as_third_geometry() {
        let mut s = system();
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let node = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let _ = s.app.take_log();
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], node)
            .expect("a patterned dimension");
        assert_eq!(
            s.app.take_log(),
            ["dimension_type(20)", "pattern_multiplier(20, 2, 3) = 2"]
        );
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PATTERNED);
        assert_eq!(s.d_nodes[d].extra, [Some(node), None]);
        let data = *s.patterned_d(d).expect("the patterned data");
        assert_eq!((data.pattern, data.multiplier, data.circular), (node, 2, false));
        assert_eq!(s.g_nodes[node].app_d_nodes, vec![d]);
        s.app.multipliers.insert(20, -3);
        s.update_pattern_multiplier(d);
        assert_eq!(s.patterned_d(d).map(|data| data.multiplier), Some(-3));
    }

    #[test]
    fn the_flood_fill_joins_the_reference_and_its_pattern_node() {
        let mut s = system();
        let point = s.add_g(AppPtr::from_addr(4)).expect("the point");
        let node = s.add_pattern(AppPtr::from_addr(10), point).expect("a circular pattern");
        assert_eq!(s.pattern_associated(point), vec![node]);
        assert_eq!(s.pattern_associated(node), vec![point]);
        assert!(s.partition());
        assert_eq!(s.partition_of(point), s.partition_of(node));
    }

    #[test]
    fn the_table_of_the_patterned_d_node_goes_by_slot_with_no_base_slot() {
        let table = super::PATTERNED_D_OVERRIDES;
        assert!(
            table.windows(2).all(|w| w[0].0 < w[1].0),
            "one row for each slot, by slot"
        );
        assert!(!table.iter().any(|row| matches!(row.0, 21 | 258)), "the base slots");
    }

    #[test]
    #[should_panic(expected = "DCM2_patterned_d_node::compute_output_status (0x7bdf70, slot 42")]
    fn a_base_function_stops_at_an_override_of_the_patterned_d_node() {
        let mut s = system();
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let node = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], node)
            .expect("a patterned dimension");
        s.stop_at_override(d, 21);
        s.stop_at_override(d, 42);
    }
}
