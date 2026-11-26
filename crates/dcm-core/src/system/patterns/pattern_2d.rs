//! The 2D pattern (task B.4, part q): the 2D pattern node, the PATTERNED_2D d node, and the 2D pattern star.
//!
//! A 2D pattern node (`DCM2_patt2d_g_node`, 0x230 bytes, vtable 0xe01290) is a g node with a `DCM2_patt2d` geometry
//! (type 25, 0x1B0 bytes, vtable 0xddd278). The node has two references (+528, +536), and the geometry has two values
//! (+392, +400). A PATTERNED_2D (26) d node (`DCM2_patt2d_ext_d_node`, 0x148 bytes, vtable 0xe00820) has the 2D pattern
//! node as its third geometry. Its dimension data is a `DCM2_patt2d_dimension_data` (vtable 0xdb6588) with the two
//! multipliers (+144, +148).
//!
//! Slot 89 of the d node (`prepare_for_resolve`, 0x7a6a90) makes a `DCM2_patt2d_star` (0x238 bytes, vtable 0xe01e18), a
//! subclass of `DCM2_rigid_star_node`, with three star d nodes `DCM2_patt2d_star_d_node` (0x138 bytes, vtable
//! 0xe034d0) of the type 62 (`PATT2D_INT`), a subclass of `DCM2_rigid_star_d_node`.
//!
//! The four tables of this module give the slots of the four classes that differ from their base classes, read in the
//! relocations of `.data.rel.ro`.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::system::nodes::{DNode, GNode, Geometry};
use crate::system::{Partition, System};

/// The data of a 2D pattern geometry: `DCM2_patt2d` (0x1B0 bytes, constructor 0x5bdb50).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Pattern2dGeometry {
    /// The two values (+392, +400): `patt2d_values` (slot 87, 0x5b9720) reads them. The constructor writes 0.0.
    pub values: [f64; 2],
    /// The application supplies the values (+408): the geometry read writes 1 if `pattern_2d_start_value` gives 1
    /// (specified). The constructor writes 0.
    pub app_supplies: bool,
    /// The geometries of the two references (+416, +424). The original keeps the geometry objects (g node +208). The
    /// port keeps the g nodes, thus a read of a reference uses the functions of the port for a g node.
    pub references: [Id<GNode>; 2],
}

/// The data of a 2D pattern node: `DCM2_patt2d_g_node` (+528 thru +559). `DCM2_make_patt2d_node` (0x7aa660) writes the
/// two references and zero into the other two fields.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pattern2dData {
    /// The two reference g nodes (+528, +536)
    pub references: [Id<GNode>; 2],
    /// The two g nodes +544 and +552. `compute` (0x7a9080) reads slot 86 of their geometries (`pattern_value`), and
    /// `on_erase` (0x7a6720) clears them. Interpretation from `make_dependee_intermediaries` (0x7a6d20): the linear
    /// pattern nodes of the two directions.
    pub intermediates: [Option<Id<GNode>>; 2],
}

/// The data of a `DCM2_patt2d_ext_d_node` (PATTERNED_2D, 26, 0x148 bytes, constructor 0x7a9520, vtable 0xe00820) and of
/// its `DCM2_patt2d_dimension_data` (constructor 0x387630).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Patterned2dD {
    /// The 2D pattern node (+312): `patt2d_g_node` (slot 217, 0x34bf60)
    pub pattern: Id<GNode>,
    /// The star (+320): `construction_star_node` (slot 285, 0x7a5ac0). The constructor writes null, and
    /// `prepare_for_resolve` (0x7a6a90) writes the new star.
    pub star: Option<Id<GNode>>,
    /// The two multipliers of the dimension data (+144, +148): `patt2d_multipliers` (0x380950) gives them
    pub multipliers: [i32; 2],
}

/// One slot of a class of the 2D pattern that differs from the base class.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pattern2dSlot {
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
const fn row(slot: u16, name: &'static str, address: u32, ported: bool) -> Pattern2dSlot {
    Pattern2dSlot {
        slot,
        name,
        address,
        ported,
    }
}

/// The slots of `DCM2_patt2d_g_node` (0xe01290) that differ from `DCM2_g_node` (0xe0cb18), slots 2 to 366.
///
/// The port functions of the ported rows: `update_pattern_2d_cache` (45) and the field `GNode::pattern_2d` (136).
pub const PATTERN_2D_G_SLOTS: &[Pattern2dSlot] = &[
    row(21, "DCM2_patt2d_g_node::erase", 0x7a_60a0, false),
    row(44, "DCM2_patt2d_g_node::on_erase", 0x7a_6720, false),
    row(45, "DCM2_patt2d_g_node::update_cache", 0x7a_6060, true),
    row(68, "DCM2_patt2d_g_node::set_output_status", 0x7a_6110, false),
    row(136, "DCM2_patt2d_g_node::patt2d_g_node", 0x7a_e650, true),
    row(156, "DCM2_patt2d_g_node::get_g", 0x7a_7370, false),
    row(163, "DCM2_patt2d_g_node::associated", 0x7a_5ae0, false),
    row(185, "DCM2_patt2d_g_node::compute", 0x7a_9080, false),
    row(194, "DCM2_patt2d_g_node::initialise", 0x7a_5fd0, false),
    row(195, "DCM2_patt2d_g_node::activate", 0x7a_5ad0, false),
    row(
        197,
        "DCM2_patt2d_g_node::initialise_after_constraints",
        0x7a_7810,
        false,
    ),
    row(317, "DCM2_patt2d_g_node::replace_ref", 0x7a_5b40, false),
    row(318, "DCM2_patt2d_g_node::generate_foa_data", 0x53_4d50, false),
    row(329, "DCM2_patt2d_g_node::update_comps_from_classes", 0x49_5030, false),
    row(357, "DCM2_patt2d_g_node::export_dependencies", 0x59_5400, false),
    row(358, "DCM2_patt2d_g_node::export_class", 0x59_5520, false),
    row(363, "DCM2_patt2d_g_node::export_name", 0x7a_e660, false),
];

/// The slots of `DCM2_patt2d_ext_d_node` (0xe00820) that differ from `DCM2_d_node` (0xdb7590), slots 2 to 333.
///
/// The port function of the ported row: the field `System::patterned_2d` (217).
pub const PATTERNED_2D_D_SLOTS: &[Pattern2dSlot] = &[
    row(21, "DCM2_patt2d_ext_d_node::erase", 0x7a_5d00, false),
    row(37, "DCM2_patt2d_ext_d_node::clean_up", 0x7a_5c70, false),
    row(52, "DCM2_patt2d_ext_d_node::activate", 0x7a_67f0, false),
    row(89, "DCM2_patt2d_ext_d_node::prepare_for_resolve", 0x7a_6a90, false),
    row(118, "DCM2_patt2d_ext_d_node::associated", 0x7a_5cd0, false),
    row(150, "DCM2_patt2d_ext_d_node::export_class", 0x36_1ce0, false),
    row(151, "DCM2_patt2d_ext_d_node::export_name", 0x7a_e6a0, false),
    row(174, "DCM2_patt2d_ext_d_node::third_gnode", 0x7a_e690, false),
    row(214, "DCM2_patt2d_ext_d_node::patt2d_ext_d_node", 0x7a_e680, false),
    row(217, "DCM2_patt2d_ext_d_node::patt2d_g_node", 0x34_bf60, true),
    row(284, "DCM2_patt2d_ext_d_node::null_star_pointer", 0x7a_e670, false),
    row(285, "DCM2_patt2d_ext_d_node::construction_star_node", 0x7a_5ac0, false),
    row(307, "DCM2_patt2d_ext_d_node::get_g", 0x7a_5e50, false),
];

/// The slots of `DCM2_patt2d_star` (0xe01e18) that differ from `DCM2_rigid_star_node` (0xe0ee28), slots 2 to 374.
pub const PATTERN_2D_STAR_SLOTS: &[Pattern2dSlot] = &[
    row(144, "DCM2_patt2d_star::patt2d_star", 0x7a_e6b0, false),
    row(185, "DCM2_patt2d_star::compute", 0x7a_5bc0, false),
    row(362, "DCM2_patt2d_star::export_class_pass_two", 0x59_8170, false),
    row(363, "DCM2_patt2d_star::export_name", 0x7a_e6e0, false),
    row(368, "DCM2_patt2d_star::originating", 0x7a_e6d0, false),
    row(369, "DCM2_patt2d_star::ext", 0x7a_e6c0, false),
];

/// The slots of `DCM2_patt2d_star_d_node` (0xe034d0) that differ from `DCM2_rigid_star_d_node` (0xe1b6d8), slots 2 to
/// 333.
pub const PATTERN_2D_STAR_D_SLOTS: &[Pattern2dSlot] = &[
    row(132, "DCM2_patt2d_star_d_node::allocate_foa_data", 0x53_e840, false),
    row(151, "DCM2_patt2d_star_d_node::export_name", 0x7a_e740, false),
    row(156, "DCM2_patt2d_star_d_node::effective_value", 0x7a_5c40, false),
    row(215, "DCM2_patt2d_star_d_node::patt2d_star_d_node", 0x7a_e6f0, false),
    row(
        298,
        "DCM2_patt2d_star_d_node::original_dimension_data",
        0x7a_e700,
        false,
    ),
    row(332, "DCM2_patt2d_star_d_node::g_comp_satisfied", 0x7a_5c60, false),
];

/// Find the row of `slot` in `table` that has no port. O(k) in the rows of the table.
fn unported(table: &[Pattern2dSlot], slot: u16) -> Option<&Pattern2dSlot> {
    table.iter().find(|row| row.slot == slot && !row.ported)
}

impl<F: Application> System<F> {
    /// `DCM_add_pattern_2d(ds, ap, g1, g2)` (0x39a8b0): a 2D pattern of the references `g1` and `g2`. The manager
    /// function `DCM2_idim_sys_manager::add_patt2d` (0x690120) merges the partitions of `g1` and `g2` (slot 28 of each,
    /// then `merge`), calls the partition function `DCM2_idimension_system::add_patt2d` (0x641030), then deletes the
    /// two checkers.
    ///
    /// Slot 7 (`allowed_to_add_v`) and slot 29 (`new_g_node`) of the manager are the base functions. A null `g1` or
    /// `g2` is not possible in the port. With the callbacks of COMSOL, the add makes no callback: the geometry read of
    /// the 2D pattern calls `pattern_2d_start_value`, which COMSOL does not register. O(n) in the nodes of the merged
    /// partitions.
    pub fn add_pattern_2d(&mut self, ap: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Option<Id<GNode>> {
        let (p1, p2) = (self.partition_of(g1), self.partition_of(g2));
        let p = self.merge_many(p1, p2, None, None);
        let node = self.add_pattern_2d_to_partition(p, ap, g1, g2);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        Some(node)
    }

    /// The partition function `DCM2_idimension_system::add_patt2d(ap, g1, g2)` (0x641030): `reset(true)`,
    /// [`Self::make_pattern_2d_node`], slot 154 of `g1` and of `g2` (`add_application_g_node`, 0x5e7270) with the new
    /// node, and slot 45 of the new node (`update_cache(true, true, true, 0)`). O(1) plus the reset of the partition.
    fn add_pattern_2d_to_partition(&mut self, p: Id<Partition>, ap: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Id<GNode> {
        self.reset_partition(p, true);
        let node = self.make_pattern_2d_node(p, ap, g1, g2);
        self.g_nodes[g1].app_g_nodes.push(node);
        self.g_nodes[g2].app_g_nodes.push(node);
        self.update_pattern_2d_cache(node, true);
        node
    }

    /// `DCM2_make_patt2d_node(ap, g1, g2, list)` (0x7aa660): the 2D pattern node of the references `g1` and `g2` in the
    /// list `unknown` (+56) of the partition `p`. O(1).
    ///
    /// The geometry is a `DCM2_patt2d` (0x5bdb50) with the type 25, the geometries of `g1` and `g2`, and the last
    /// argument 0: an application geometry (+32 = 1) with the pointer `ap`. The g node constructor (0x5e4ee0) gets the
    /// type 25. It calls `set_creation_number` and `set_degrees_of_freedom` (4 freedoms). Then the node gets the vtable
    /// 0xe01290, the references (+528, +536), and zero in +544 thru +559.
    fn make_pattern_2d_node(&mut self, p: Id<Partition>, ap: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::PATTERN_2D, ap, false);
        geometry.pattern_2d = Some(Pattern2dGeometry {
            values: [0.0, 0.0],
            app_supplies: false,
            references: [g1, g2],
        });
        let bonds = self.bond_lists.insert(NodeList::new());
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        self.g_nodes[node].pattern_2d = Some(Box::new(Pattern2dData {
            references: [g1, g2],
            intermediates: [None, None],
        }));
        node
    }

    /// Slot 45 of a 2D pattern node: `DCM2_patt2d_g_node::update_cache(a1, a2, all, opts)` (0x7a6060). O(1).
    ///
    /// The cache status of the partition (slot 28) becomes 2. Then slot 175 of the geometry
    /// (`DCM2_patt2d::update_cached_value(all)`, 0x5b14e0) reads the start values: for an application geometry,
    /// `pattern_2d_start_value` (frustum slot 123). The answer 1 (specified) writes the two values (+392, +400) and
    /// sets +408. The function has no cache optimiser test and no slot 320.
    ///
    /// # Panics
    ///
    /// If `node` is not a 2D pattern node.
    pub(crate) fn update_pattern_2d_cache(&mut self, node: Id<GNode>, all: bool) {
        let _ = all;
        assert!(
            self.geometry(node).pattern_2d.is_some(),
            "update_cache (0x7a6060) of the g node {node:?}, which is not a 2D pattern node"
        );
        self.update_cache_status(2);
        let geometry = self.geometry(node);
        if geometry.internal {
            return;
        }
        let (code, value1, value2) = self.app.pattern_2d_start_value(geometry.app);
        if code.0 != 0 {
            let data = self
                .geometry_mut(node)
                .pattern_2d
                .as_mut()
                .expect("a 2D pattern geometry");
            data.app_supplies = true;
            data.values = [value1, value2];
        }
    }

    /// The stop of a base function of the port at a slot that `DCM2_patt2d_g_node` overrides with a function that has
    /// no port ([`PATTERN_2D_G_SLOTS`]). Each other node returns. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `g` is a 2D pattern node and its class overrides `slot` with a function that has no port: task B.4.
    pub fn stop_at_pattern_2d_slot(&self, g: Id<GNode>, slot: u16) {
        if self.g_nodes[g].pattern_2d.is_none() {
            return;
        }
        if let Some(row) = unported(PATTERN_2D_G_SLOTS, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of a 2D pattern node) comes with task B.4",
                row.name, row.address
            );
        }
    }

    /// The stop of `stop_at_override` for a PATTERNED_2D d node ([`PATTERNED_2D_D_SLOTS`]). Each other d node returns.
    /// O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `d` is a PATTERNED_2D d node and its class overrides `slot` with a function that has no port: task B.4.
    pub(crate) fn stop_at_patterned_2d_override(&self, d: Id<DNode>, slot: u16) {
        if !self.patterned_2d.contains_key(&d) {
            return;
        }
        if let Some(row) = unported(PATTERNED_2D_D_SLOTS, slot) {
            panic!(
                "{} ({:#x}, slot {slot} of a PATTERNED_2D d node) comes with task B.4",
                row.name, row.address
            );
        }
    }

    /// Return the data of a PATTERNED_2D d node, or `None` for each other d node. O(1).
    #[must_use]
    pub fn patterned_2d_d(&self, d: Id<DNode>) -> Option<&Patterned2dD> {
        self.patterned_2d.get(&d)
    }

    /// `DCM2_patt2d_g_node::allows_d_node(pattern, g1, g2)` (0x7a9b50): `true` if a new PATTERNED_2D d node can join
    /// `g1` and `g2` with the 2D pattern node `pattern`. O(n) in the bonds of `g1` and `g2`.
    ///
    /// 1. `g1` equal to `g2`, or two different geometry types of slot 303 (`copy_base`, the node itself for a node
    ///    that is not a copy) give `false`.
    /// 2. The scan of all the bonds of `g1` from the head (+168): the first PATTERNED_2D d node of `pattern` (slot 214,
    ///    then slot 217) gives `false` if `g1` is the g node of its second bond. Else the scan of `g2` follows.
    /// 3. The scan of all the bonds of `g2`: a PATTERNED_2D d node of `pattern` gives `false`. Else the result is
    ///    `true`.
    #[must_use]
    pub fn allows_pattern_2d_d_node(&self, pattern: Id<GNode>, g1: Id<GNode>, g2: Id<GNode>) -> bool {
        if g1 == g2 || self.geometry(g1).kind != self.geometry(g2).kind {
            return false;
        }
        let first = |g: Id<GNode>| {
            crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .map(|h| self.bonds[h].d_node)
                .find(|d| self.patterned_2d.get(d).is_some_and(|data| data.pattern == pattern))
        };
        if let Some(d) = first(g1) {
            let second = self.bonds[self.d_nodes[d].bonds[1]].g_node;
            if second == g1 {
                return false;
            }
        }
        first(g2).is_none()
    }

    /// The part of the constructor `DCM2_patt2d_ext_d_node(null, g1, g2, pattern, list, ad, a7)` (0x7a9520) after the
    /// constructor of `DCM2_three_way_d_node` (0x40de40), which is `new_d_node` and the hx node of the 2D pattern node.
    /// O(1).
    ///
    /// The d node gets the 2D pattern node (+312) and null in the star (+320). Then `set_n_constraints`. The dimension
    /// data of the type 26 is a `DCM2_patt2d_dimension_data` (0x387630): its multipliers (+144, +148) are 0, because
    /// the dimension object (+136) is null.
    pub(crate) fn init_patterned_2d_d_node(&mut self, d: Id<DNode>, pattern: Id<GNode>) {
        self.patterned_2d.insert(
            d,
            Patterned2dD {
                pattern,
                star: None,
                multipliers: [0, 0],
            },
        );
        self.set_n_constraints(d);
    }

    /// The first step of `DCM2_patt2d_dimension_data::update_cache(true)` (0x385af0): the two multipliers (+144, +148)
    /// from the callback `pattern_2d_multipliers(d, g1, g2, &m1, &m2)` (frustum slot 36) with the application pointers
    /// of the dimension and of the geometries of the two ends. The dimension object (+136) is null. O(1).
    ///
    /// The caller runs the base refresh of the dimension data (`DCM2_dimension_data::update_cache`) after this step.
    ///
    /// # Panics
    ///
    /// If `d` is not a PATTERNED_2D d node.
    pub(crate) fn update_pattern_2d_multipliers(&mut self, d: Id<DNode>) {
        assert!(
            self.patterned_2d.contains_key(&d),
            "the d node {d:?} is not a PATTERNED_2D d node"
        );
        let [h1, h2] = self.d_nodes[d].bonds;
        let ad = self.d_nodes[d].app;
        let g1 = self.geometry(self.bonds[h1].g_node).app;
        let g2 = self.geometry(self.bonds[h2].g_node).app;
        let (m1, m2) = self.app.pattern_2d_multipliers(ad, g1, g2);
        if let Some(data) = self.patterned_2d.get_mut(&d) {
            data.multipliers = [m1, m2];
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{PATTERN_2D_G_SLOTS, PATTERN_2D_STAR_D_SLOTS, PATTERN_2D_STAR_SLOTS, PATTERNED_2D_D_SLOTS};
    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1 along x, the line 2 along y, the point 3 at the origin, and the point 4 at (2.25, 1.75),
    /// as the scenario `p4_pattern_2d`. Return the system and the four g nodes.
    pub(crate) fn system() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(4, Shape::Point([2.25, 1.75]));
        let g = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        (s, g)
    }

    #[test]
    fn the_add_makes_a_2d_pattern_node_with_its_two_references_and_no_callback() {
        let (mut s, g) = system();
        let _ = s.app.take_log();
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        assert!(s.app.take_log().is_empty(), "no callback with the default start values");
        let geometry = s.geometry(node);
        assert_eq!(geometry.kind, GeometryKind::PATTERN_2D);
        assert!(!geometry.internal, "an application geometry");
        assert_eq!(geometry.creation_number, 5, "the next number after the four geometries");
        let data = geometry.pattern_2d.expect("the 2D pattern geometry");
        assert_eq!((data.values, data.app_supplies), ([0.0, 0.0], false));
        assert_eq!(data.references, [g[0], g[1]]);
        let node_data = *s.g_nodes[node].pattern_2d.as_deref().expect("the 2D pattern node");
        assert_eq!(node_data.references, [g[0], g[1]]);
        assert_eq!(node_data.intermediates, [None, None]);
        assert_eq!(s.g_nodes[g[0]].app_g_nodes, vec![node]);
        assert_eq!(s.g_nodes[g[1]].app_g_nodes, vec![node]);
        assert_eq!(s.g_nodes[node].freedoms, 4);
        assert_eq!(s.globals.cache_status, 2);
    }

    /// Add the 2D pattern 10 of the lines, the PATTERNED_2D d node 20 on the points with the multipliers (1, 2), and the
    /// two steps 21 (2.0) and 22 (1.0). Return the system, the g nodes (the pattern node last), and the d node.
    pub(crate) fn patterned() -> (System<TestApp>, Vec<Id<GNode>>, Id<crate::system::nodes::DNode>) {
        let (mut s, mut g) = system();
        s.app.dimensions.insert(20, (DType::Patterned2d, 0.0));
        s.app.dimensions.insert(21, (DType::Pattern2dValue1, 2.0));
        s.app.dimensions.insert(22, (DType::Pattern2dValue2, 1.0));
        s.app.multipliers_2d.insert(20, (1, 2));
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        g.push(node);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[2], g[3], node)
            .expect("a PATTERNED_2D d node");
        for a in [21, 22] {
            s.add_r(AppPtr::from_addr(a), node).expect("a step");
        }
        (s, g, d)
    }

    #[test]
    fn a_patterned_2d_dimension_reads_its_two_multipliers_and_has_the_pattern_as_third_geometry() {
        let (mut s, g) = system();
        s.app.dimensions.insert(20, (DType::Patterned2d, 0.0));
        s.app.multipliers_2d.insert(20, (1, 2));
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        let _ = s.app.take_log();
        let d = s
            .add_d3(AppPtr::from_addr(20), g[2], g[3], node)
            .expect("a PATTERNED_2D d node");
        assert_eq!(
            s.app.take_log(),
            ["dimension_type(20)", "pattern_2d_multipliers(20, 3, 4) = (1, 2)"]
        );
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::PATTERNED_2D);
        assert_eq!(s.d_nodes[d].extra, [Some(node), None]);
        let data = *s.patterned_2d_d(d).expect("the PATTERNED_2D data");
        assert_eq!((data.pattern, data.star, data.multipliers), (node, None, [1, 2]));
        assert!(
            !s.allows_pattern_2d_d_node(node, g[3], g[2]),
            "the second end of the d node of the pattern"
        );
        assert!(!s.allows_pattern_2d_d_node(node, g[2], g[0]), "a point and a line");
        assert!(!s.allows_pattern_2d_d_node(node, g[2], g[2]), "one geometry");
    }

    #[test]
    fn the_two_steps_are_plain_r_nodes_on_the_2d_pattern_node() {
        let (s, g, _) = patterned();
        let kinds: Vec<_> = s.g_nodes[g[4]].app_r_nodes.iter().map(|&r| s.r_nodes[r].kind).collect();
        assert_eq!(
            kinds,
            [ConstraintKind::PATTERN_2D_VALUE_1, ConstraintKind::PATTERN_2D_VALUE_2]
        );
    }

    #[test]
    fn the_tables_go_by_slot() {
        for table in [
            PATTERN_2D_G_SLOTS,
            PATTERNED_2D_D_SLOTS,
            PATTERN_2D_STAR_SLOTS,
            PATTERN_2D_STAR_D_SLOTS,
        ] {
            assert!(table.windows(2).all(|w| w[0].slot < w[1].slot));
            assert!(table.iter().all(|r| r.address != 0));
        }
    }

    #[test]
    #[should_panic(expected = "DCM2_patt2d_g_node::initialise (0x7a5fd0, slot 194 of a 2D pattern node)")]
    fn the_guard_stops_at_a_slot_of_the_2d_pattern_node_with_no_port() {
        let (mut s, g) = system();
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        s.stop_at_pattern_2d_slot(g[2], 194);
        s.stop_at_pattern_2d_slot(node, 45);
        s.stop_at_pattern_2d_slot(node, 194);
    }
}
