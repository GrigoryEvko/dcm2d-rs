//! The arc length d node: `DCM2_arc_length_d_node` (ARC_LENGTH, 31, 0x190 bytes, constructor 0x2847a0, vtable
//! 0xd9f198) on two points and a circle (task C.1ey).
//!
//! The partition `add_d` on three geometries (0x642db0) makes the d node on the two points g1 and g2. The circle g3
//! is at +312, and its `DCM2_hx_node` (0x61f070) is at +304: the port keeps g3 in [`DNode::extra`]. The other fields
//! of the class are in [`ArcLengthD`], in the map `System::arc_lengths`.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::effectively_fixed::geometries_coincident;
use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The internal status `NOT_RESOLVABLE` (2).
const NOT_RESOLVABLE: i32 = 2;

/// π, the winding angle that the constructor and a refresh with no start value write (+344, the qword
/// 0x400921FB54442D18).
pub const DEFAULT_WINDING_ANGLE: f64 = std::f64::consts::PI;

/// The fields of a `DCM2_arc_length_d_node` after the fields of the base class.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ArcLengthD {
    /// The three qwords +320, +328, and +336. The constructor writes 0.
    pub qwords_320: [u64; 3],
    /// The winding angle (+344): π after the constructor, or the start value of the application
    pub winding_angle: f64,
    /// The byte +352: `true` if `winding_angle_start_value` gave a start value in the last refresh
    pub has_start_value: bool,
    /// The five qwords +360 thru +392. The constructor writes 0. The qword +368 is the g node of the winding angle.
    pub qwords_360: [u64; 5],
}

impl Default for ArcLengthD {
    fn default() -> Self {
        Self {
            qwords_320: [0; 3],
            winding_angle: DEFAULT_WINDING_ANGLE,
            has_start_value: false,
            qwords_360: [0; 5],
        }
    }
}

/// One slot of `DCM2_arc_length_d_node` (0xd9f198) that differs from `DCM2_d_node` (0xdb7590).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ArcLengthSlot {
    /// The slot
    pub slot: u16,
    /// The name of the function
    pub name: &'static str,
    /// The address of the function
    pub address: u32,
    /// `true` if the port dispatches the slot to its own function. Else a base function of the port stops at the slot.
    pub ported: bool,
}

/// Make one row of [`ARC_LENGTH_D_SLOTS`].
const fn row(slot: u16, name: &'static str, address: u32, ported: bool) -> ArcLengthSlot {
    ArcLengthSlot {
        slot,
        name,
        address,
        ported,
    }
}

/// The slots of `DCM2_arc_length_d_node` (0xd9f198) that differ from `DCM2_d_node` (0xdb7590), slots 2 to 332,
/// measured in the relocations of `.data.rel.ro`. The destructors (slots 0 and 1) are not in the table.
///
/// The port functions of the ported rows: `System::update_arc_length_cache` (50), the field [`DNode::extra`] (174
/// and 178), and the map `System::arc_lengths` (218).
pub const ARC_LENGTH_D_SLOTS: &[ArcLengthSlot] = &[
    row(21, "DCM2_arc_length_d_node::erase", 0x28_3f10, false),
    row(37, "DCM2_arc_length_d_node::clean_up", 0x28_3880, false),
    row(42, "DCM2_arc_length_d_node::compute_output_status", 0x28_39a0, false),
    row(50, "DCM2_arc_length_d_node::update_cache", 0x28_4560, true),
    row(56, "DCM2_arc_length_d_node::make_readout", 0x28_38b0, false),
    row(85, "DCM2_arc_length_d_node::move_supports", 0x28_35e0, false),
    row(92, "DCM2_arc_length_d_node::measured_value", 0x28_4ab0, false),
    row(94, "DCM2_arc_length_d_node::required_value", 0x28_3bb0, false),
    row(95, "DCM2_arc_length_d_node::solved_value", 0x28_40f0, false),
    row(104, "DCM2_arc_length_d_node::pseudo_fixed", 0x28_3af0, false),
    row(150, "DCM2_arc_length_d_node::export_class", 0x36_1f30, false),
    row(151, "DCM2_arc_length_d_node::export_name", 0x28_7c10, false),
    row(171, "DCM2_arc_length_d_node::output_winding_angle", 0x28_3c30, false),
    row(174, "DCM2_arc_length_d_node::third_gnode", 0x28_7bf0, true),
    row(178, "DCM2_arc_length_d_node::arc_length_cir_gn", 0x28_35d0, true),
    row(179, "DCM2_arc_length_d_node::winding_angle", 0x28_3df0, false),
    row(218, "DCM2_arc_length_d_node::arc_length_d_node", 0x28_7c00, true),
    row(257, "DCM2_arc_length_d_node::external_measured_value", 0x28_4b80, false),
    row(307, "DCM2_arc_length_d_node::get_g", 0x28_4360, false),
];

/// Find the row of `slot` in [`ARC_LENGTH_D_SLOTS`] that has no port. O(k) in the rows of the table.
fn unported(slot: u16) -> Option<&'static ArcLengthSlot> {
    ARC_LENGTH_D_SLOTS.iter().find(|row| row.slot == slot && !row.ported)
}

impl<F: Application> System<F> {
    /// `DCM2_arc_length_d_node::DCM2_arc_length_d_node(null, g1, g2, g3, list, ad, false)` (0x2847a0): the plain d
    /// node of the type 31 on the points g1 and g2, then the circle g3 (+312) and its hx node (+304). O(n) in the
    /// application d nodes of g3.
    ///
    /// The fields of [`ArcLengthD`] get their constructor values: the winding angle is π.
    pub(super) fn new_arc_length_d_node(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
    ) -> Id<DNode> {
        let d = self.new_d_node(p, ad, g1, g2, ConstraintKind::ARC_LENGTH);
        self.arc_lengths.insert(d, ArcLengthD::default());
        self.new_hx_node(d, g3, 0);
        d
    }

    /// The circle of an arc length d node: `arc_length_cir_gn` (slot 178, 0x2835d0) and `third_gnode` (slot 174,
    /// 0x287bf0) give +312. O(1).
    ///
    /// # Panics
    ///
    /// If `d` has no third geometry.
    pub(crate) fn arc_length_circle(&self, d: Id<DNode>) -> Id<GNode> {
        self.d_nodes[d].extra[0].expect("an arc length d node has its circle at +312")
    }

    /// `DCM2_arc_length_d_node::update_cache(full)` (slot 50, 0x284560), after the refresh of the base class. O(1).
    ///
    /// The function asks `winding_angle_start_value(&angle, ad)` (frustum slot 97) with the winding angle (+344), and
    /// the answer goes to +352. With an answer that is not 0, the scalar freedom of the winding angle g node (+368)
    /// gets the start value if `full` is true. With the answer 0, the winding angle becomes π, and the winding angle
    /// g node gets its slot 370.
    ///
    /// # Panics
    ///
    /// If the d node has a winding angle g node (+368, task C.1ey).
    pub(crate) fn update_arc_length_cache(&mut self, d: Id<DNode>, full: bool) {
        let _ = full;
        let ad = self.d_nodes[d].app;
        let (code, value) = self.app.winding_angle_start_value(ad);
        let data = self.arc_lengths.get_mut(&d).expect("the class of an arc length d node");
        assert!(
            data.qwords_360[1] == 0,
            "the start value of the winding angle g node of an arc length d node (0x284560) comes with task C.1ey"
        );
        data.has_start_value = code != 0;
        if code != 0 {
            data.winding_angle = value;
        } else {
            data.winding_angle = DEFAULT_WINDING_ANGLE;
        }
    }

    /// The arc length d node of `d`: slot 218 (`arc_length_d_node`) gives `d` for the class (0x287c00) and null for
    /// a plain d node (0x2876c0). O(1).
    pub(crate) fn is_arc_length(&self, d: Id<DNode>) -> bool {
        self.arc_lengths.contains_key(&d)
    }

    /// The arc length d nodes of the dimension list (+104) of `p`, from the head. O(d) in the d nodes.
    fn arc_lengths_of(&self, p: Id<Partition>) -> Vec<Id<DNode>> {
        let mut arcs = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        arcs.retain(|&d| self.is_arc_length(d));
        arcs
    }

    /// `DCM2_idimension_system::mark_unresolvable_arc_length_dimensions()` (0x284d10) on the partition `p`. O(d·b)
    /// for d d nodes and b bonds of a first point.
    ///
    /// The first loop walks the dimension list from the head. An arc length d node with the internal status 2 or 14
    /// or with a variable (+128) does not change. For each other one:
    ///
    /// 1. If its two points have the same identity class (+144, more than 0), the arc is a full circle (decompiled
    ///    lines 166 thru 216).
    /// 2. Else `store_all_bonds(g1, ARC_LENGTH)` (0x5ecc80) collects the arc length d nodes of the first point. Each
    ///    other one that is not of the status 2 or 14, has no variable, and has a circle of the same identity class
    ///    as the circle of `d` gives the tests of two arcs on one circle (decompiled lines 241 thru 476).
    ///
    /// The second loop (decompiled lines 477 thru 620) acts only if the count of the arc length d nodes (global data
    /// +100) is more than 3 and +8 is more than 1, and only on an arc length d node with a variable.
    ///
    /// # Panics
    ///
    /// For the full circle (step 1), for two arcs on one circle (step 2), and for more than 3 arc length d nodes with
    /// one variable (the second loop, task C.1ey).
    pub(crate) fn mark_unresolvable_arc_length_dimensions(&mut self, p: Id<Partition>) {
        let arcs = self.arc_lengths_of(p);
        let skipped = |s: &Self, d: Id<DNode>| {
            matches!(s.d_status(d), 2 | 14) || s.variable_of_dimension(d).is_some() || !s.is_arc_length(d)
        };
        for &d in &arcs {
            if skipped(self, d) {
                continue;
            }
            let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
            let class = self.g_nodes[g1].identity_class;
            assert!(
                class <= 0 || class != self.g_nodes[g2].identity_class,
                "the arc length d node of a full circle in mark_unresolvable_arc_length_dimensions (0x284d10) comes \
                 with task C.1ey"
            );
            let mut stack = Vec::new();
            self.store_all_bonds_of_kind(g1, ConstraintKind::ARC_LENGTH, None, &mut stack);
            let circle = self.g_nodes[self.arc_length_circle(d)].identity_class;
            // The original reads the stack from the bottom (index 0 up), thus from the last push.
            for &h in stack.iter().rev() {
                let other = self.bonds[h].d_node;
                if other == d || skipped(self, other) {
                    continue;
                }
                let class = self.g_nodes[self.arc_length_circle(other)].identity_class;
                assert!(
                    class <= 0 || class != circle,
                    "two arc length d nodes on one circle in mark_unresolvable_arc_length_dimensions (0x284d10) come \
                     with task C.1ey"
                );
            }
        }
        // The port has no field for the global data +8, thus the stop also covers the condition +8 <= 1.
        if self.partitions[p].global_data.arc_lengths > 3 {
            assert!(
                !arcs.iter().any(|&d| self.variable_of_dimension(d).is_some()),
                "the arc length d nodes with variables in mark_unresolvable_arc_length_dimensions (0x284d10) come \
                 with task C.1ey"
            );
        }
    }

    /// `DCM2_idimension_system::process_arc_length_dimensions()` (0x2871b0) on the partition `p`. O(d) in the d
    /// nodes.
    ///
    /// For each arc length d node of the dimension list with an active first bond (+52 is not 1), from the head:
    ///
    /// 1. Two points of the same identity class (+144, more than 0): `construct_circ` (0x285e60).
    /// 2. Else, if the manager globals byte +19 is 0 and option 1038100 (`FX2D_BEHAVIOUR`) is 0, and if one of the two
    ///    points is not `end_point_coincident` (0x283a70) with the circle: slot 29 (`set_status(2, 0)`) of the d
    ///    node, of the two points, of the variable of the d node (if it has one), and of the circle. The d node does
    ///    not count.
    /// 3. Else `construct` (0x286670).
    ///
    /// After step 1 or 3, slot 58 (`set_status(14)`) of the d node. The result is `true` if one d node got step 1 or
    /// 3, and then the original calls `debug_plot`.
    ///
    /// # Panics
    ///
    /// For step 1 and step 3 (task C.1ey).
    pub(crate) fn process_arc_length_dimensions(&mut self, p: Id<Partition>) -> bool {
        for d in self.arc_lengths_of(p) {
            if self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
            let class = self.g_nodes[g1].identity_class;
            assert!(
                class <= 0 || class != self.g_nodes[g2].identity_class,
                "DCM2_arc_length_d_node::construct_circ (0x285e60) comes with task C.1ey"
            );
            let circle = self.arc_length_circle(d);
            let tested = !self.globals.use_best_code && !self.globals.options.flag(X2D_BEHAVIOUR);
            if tested && !(self.end_point_coincident(g1, circle) && self.end_point_coincident(g2, circle)) {
                self.set_d_status(d, NOT_RESOLVABLE);
                self.set_node_status(g1, NOT_RESOLVABLE);
                self.set_node_status(g2, NOT_RESOLVABLE);
                if let Some(v) = self.variable_of_dimension(d) {
                    self.set_node_status(v, NOT_RESOLVABLE);
                }
                self.set_node_status(circle, NOT_RESOLVABLE);
                continue;
            }
            panic!("DCM2_arc_length_d_node::construct (0x286670) comes with task C.1ey");
        }
        false
    }

    /// `end_point_coincident(point, circle)` (0x283a70, static): `coincident_to(circle, null, null)` of the point, or
    /// else, if the two nodes have a fixed set (`fixed_set(null, null)`, 0x5e6aa0), `DCM2_geometries_coincident`
    /// (0x5c4ab0) of the geometries of the two fixed sets with the linear and the angular resolution. O(b) in the
    /// bonds of the two nodes and of their identicals.
    fn end_point_coincident(&self, point: Id<GNode>, circle: Id<GNode>) -> bool {
        if self.coincident_to(point, circle) {
            return true;
        }
        let (Some(f1), Some(f2)) = (self.fixed_set_node(point, None), self.fixed_set_node(circle, None)) else {
            return false;
        };
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        geometries_coincident(
            &self.bond_geometry(f1),
            &self.bond_geometry(f2),
            r.linear,
            r.angular,
            &view,
        )
    }

    /// The stop of `stop_at_override` for an arc length d node ([`ARC_LENGTH_D_SLOTS`]). O(k) in the rows of the
    /// table.
    ///
    /// # Panics
    ///
    /// If the class `DCM2_arc_length_d_node` overrides `slot` and the port has no function for it.
    pub(crate) fn stop_at_arc_length_override(&self, d: Id<DNode>, slot: u16) {
        if !self.arc_lengths.contains_key(&d) {
            return;
        }
        if let Some(row) = unported(slot) {
            panic!(
                "{} ({:#x}, slot {slot} of an ARC_LENGTH d node) comes with task C.1ey",
                row.name, row.address
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{ARC_LENGTH_D_SLOTS, DEFAULT_WINDING_ANGLE};
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 and 2, the circle 3 with the center (1, 1) and the radius 2, and the arc length 10
    /// on the three geometries. The point 2 is at (`x2`, 1). Return the system, the three g nodes, and the d node.
    fn system(x2: f64) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([1.0, 3.0]));
        s.app.shapes.insert(2, Shape::Point([x2, 1.0]));
        s.app.shapes.insert(3, Shape::Circle([1.0, 1.0], 2.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.dimensions.insert(10, (DType::ArcLength, 1.5));
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("an arc length");
        (s, g, d)
    }

    #[test]
    fn the_table_goes_by_slot() {
        assert!(ARC_LENGTH_D_SLOTS.windows(2).all(|w| w[0].slot < w[1].slot));
        assert!(ARC_LENGTH_D_SLOTS.iter().all(|row| (2..332).contains(&row.slot)));
    }

    #[test]
    fn an_arc_length_has_its_circle_and_the_winding_angle_pi() {
        let (s, g, d) = system(3.0);
        assert_eq!(s.d_nodes[d].extra, [Some(g[2]), None]);
        assert_eq!(s.arc_length_circle(d), g[2]);
        let data = s.arc_lengths[&d];
        assert_eq!(data.winding_angle.to_bits(), DEFAULT_WINDING_ANGLE.to_bits());
        assert!(!data.has_start_value, "the test application gives no start value");
        // The hx node adds the d node to the circle first, then the add gives it to g1 and g2.
        assert_eq!(s.g_nodes[g[2]].app_d_nodes, vec![d]);
        assert_eq!(s.g_nodes[g[0]].app_d_nodes, vec![d]);
        assert_eq!(s.g_nodes[g[1]].app_d_nodes, vec![d]);
    }

    #[test]
    #[should_panic(
        expected = "DCM2_arc_length_d_node::compute_output_status (0x2839a0, slot 42 of an ARC_LENGTH d node)"
    )]
    fn a_base_function_stops_at_an_override() {
        let (s, _, d) = system(3.0);
        s.stop_at_override(d, 42);
    }

    #[test]
    fn a_point_off_the_circle_makes_the_arc_not_resolvable() {
        let (mut s, g, d) = system(4.0);
        let main = s.main;
        assert!(!s.process_arc_length_dimensions(main));
        assert_eq!(s.d_status(d), 2);
        for &x in &g {
            assert_eq!(s.g_status(x), 2, "the g node {x:?}");
        }
    }

    #[test]
    #[should_panic(expected = "DCM2_arc_length_d_node::construct (0x286670)")]
    fn two_fixed_points_on_a_fixed_circle_get_the_construction() {
        let (mut s, g, _) = system(3.0);
        for &x in &g {
            s.fix(x);
        }
        let main = s.main;
        s.process_arc_length_dimensions(main);
    }
}
