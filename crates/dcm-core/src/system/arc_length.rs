//! The arc length d node: `DCM2_arc_length_d_node` (ARC_LENGTH, 31, 0x190 bytes, constructor 0x2847a0, vtable
//! 0xd9f198) on two points and a circle (task C.1ey).
//!
//! The partition `add_d` on three geometries (0x642db0) makes the d node on the two points g1 and g2. The circle g3
//! is at +312, and its `DCM2_hx_node` (0x61f070) is at +304: the port keeps g3 in [`DNode::extra`]. The other fields
//! of the class are in [`ArcLengthD`], in the map `System::arc_lengths`.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::e_node::{ENode, EType, Equation, Term};
use super::effectively_fixed::geometries_coincident;
use super::nodes::{DNode, GNode, RNode, VNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The internal status `NOT_RESOLVABLE` (2).
const NOT_RESOLVABLE: i32 = 2;
/// The internal status `UNRESOLVED` (1), which `DCM2_v_node::initialise` (0xb85c00) writes.
const UNRESOLVED: i32 = 1;

/// π, the winding angle that the constructor and a refresh with no start value write (+344, the qword
/// 0x400921FB54442D18).
pub const DEFAULT_WINDING_ANGLE: f64 = std::f64::consts::PI;

/// The fields of a `DCM2_arc_length_d_node` after the fields of the base class. The constructor writes null into
/// each node field. `construct` (0x286670) writes the node fields, and `clean_up` (0x283880) writes null into each of
/// them except +320 and +328.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ArcLengthD {
    /// The internal r node of the radius (+320): a `DCM2_internal_arc_length_r_node` (vtable 0xd9fc08), if the
    /// circle has no radius variable
    pub radius_node: Option<Id<RNode>>,
    /// The internal angle d node (+328): a `DCM2_internal_arc_length_angle_d_node` (vtable 0xda0180) between the two
    /// lines
    pub angle_node: Option<Id<DNode>>,
    /// The `DCM2_arc_length_equation` (+336): slot 19 (`arc_equation`, 0x45d8f0) of the equation of the e node
    /// (+360). The port keeps the e node of the equation.
    pub equation: Option<Id<ENode>>,
    /// The winding angle (+344): π after the constructor, or the start value of the application
    pub winding_angle: f64,
    /// The byte +352: `true` if `winding_angle_start_value` gave a start value in the last refresh
    pub has_start_value: bool,
    /// The e node of the arc length equation (+360)
    pub e_node: Option<Id<ENode>>,
    /// The variable g node of the angle (+368): a `DCM2_arc_length_angle_g_node` (vtable 0xda0bf0)
    pub angle_variable: Option<Id<GNode>>,
    /// The variable g node of the radius (+376): the variable of an r node of the circle, or of the internal r node
    pub radius_variable: Option<Id<GNode>>,
    /// The two lines from the centre through the points g1 and g2 (+384 and +392)
    pub lines: [Option<Id<GNode>>; 2],
    /// The byte +40 of the arc length equation (+336): `make_explicitly_rigid` (0x45c920) sets it for a rigid d node
    /// or a d node with a variable
    pub explicitly_rigid: bool,
}

impl Default for ArcLengthD {
    fn default() -> Self {
        Self {
            radius_node: None,
            angle_node: None,
            equation: None,
            winding_angle: DEFAULT_WINDING_ANGLE,
            has_start_value: false,
            e_node: None,
            angle_variable: None,
            radius_variable: None,
            lines: [None, None],
            explicitly_rigid: false,
        }
    }
}

/// The object `DCM2_ig_arc_length_line` (0x20 bytes, vtable 0xd96bb8) at g node +336 of a line of the construction
/// of an arc length d node (`new_arc_length_line`, 0x286500).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ArcLengthLine {
    /// The arc length d node (+8)
    pub d_node: Id<DNode>,
    /// The circle (+16)
    pub circle: Id<GNode>,
    /// The point g1 or g2 of the d node that the line goes through (+24)
    pub point: Id<GNode>,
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
/// The port functions of the ported rows: `System::erase_arc_length` (21), `System::clean_up_arc_length` (37),
/// `System::arc_length_compute_output_status` (42), `System::update_arc_length_cache` (50), the field
/// [`DNode::extra`] (174 and 178), and the map `System::arc_lengths` (218).
pub const ARC_LENGTH_D_SLOTS: &[ArcLengthSlot] = &[
    row(21, "DCM2_arc_length_d_node::erase", 0x28_3f10, true),
    row(37, "DCM2_arc_length_d_node::clean_up", 0x28_3880, true),
    row(42, "DCM2_arc_length_d_node::compute_output_status", 0x28_39a0, true),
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
            data.angle_variable.is_none(),
            "the start value of the winding angle g node of an arc length d node (0x284560) comes with task C.1ey"
        );
        data.has_start_value = code != 0;
        if code != 0 {
            data.winding_angle = value;
        } else {
            data.winding_angle = DEFAULT_WINDING_ANGLE;
        }
    }

    /// `DCM2_arc_length_d_node::clean_up()` (slot 37, 0x283880) before the base clean up: null into +336, +360, +368,
    /// +376, +384, and +392. The internal r node (+320) and the internal angle d node (+328) stay. O(1).
    pub(crate) fn clean_up_arc_length(&mut self, d: Id<DNode>) {
        let data = self.arc_lengths.get_mut(&d).expect("the class of an arc length d node");
        data.equation = None;
        data.e_node = None;
        data.angle_variable = None;
        data.radius_variable = None;
        data.lines = [None, None];
    }

    /// The step of `DCM2_arc_length_d_node::erase()` (slot 21, 0x283f10) before the base erase:
    /// `DCM2_g_node::remove_application_d_node(circle, d)`, which removes the first occurrence of `d`. O(k) in the
    /// application v nodes of the circle.
    pub(crate) fn erase_arc_length(&mut self, d: Id<DNode>) {
        let circle = self.arc_length_circle(d);
        let list = &mut self.g_nodes[circle].app_d_nodes;
        if let Some(i) = list.iter().position(|&x| x == d) {
            list.remove(i);
        }
    }

    /// `DCM2_arc_length_d_node::compute_output_status(s)` (slot 42, 0x2839a0): the status of
    /// `DCM2_v_node::compute_output_status` (0xb85600), the worse of +216 and `s`. If the winding angle g node (+368)
    /// has the cf node of its v node (`cf_of_variable_v`), the result is the worse of that status and the status +216 of
    /// the actual d node (slot 65) of the v node. O(1).
    ///
    /// # Panics
    ///
    /// For a winding angle g node (task C.1ey).
    pub(crate) fn arc_length_compute_output_status(&self, d: Id<DNode>, s: i32) -> i32 {
        let status = super::statuses::worse_d_node_status(self.d_nodes[d].status, s);
        assert!(
            self.arc_lengths[&d].angle_variable.is_none(),
            "DCM2_arc_length_d_node::compute_output_status (0x2839a0) with a winding angle g node comes with task \
             C.1ey"
        );
        status
    }

    /// `true` if `d` is the internal angle d node (+328) of an arc length d node: a
    /// `DCM2_internal_arc_length_angle_d_node` (vtable 0xda0180). O(a) in the arc length d nodes.
    pub(crate) fn is_arc_length_angle_node(&self, d: Id<DNode>) -> bool {
        self.arc_lengths.values().any(|data| data.angle_node == Some(d))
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
    /// After step 1 or 3, slot 58 (`prune(14)`) of the d node. The result is `true` if one d node got step 1 or 3,
    /// and then the original calls `debug_plot`.
    ///
    /// # Panics
    ///
    /// For step 1 (task C.1ey), and for the panics of step 3 ([`Self::construct_arc_length`]).
    pub(crate) fn process_arc_length_dimensions(&mut self, p: Id<Partition>) -> bool {
        let mut constructed = false;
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
            self.construct_arc_length(p, d);
            // Slot 58 (`prune(14)`) is the base `DCM2_d_node::prune` (0x4145f0): with no helper object (+288) and no
            // t node, `prune_without_t_nodes` (0x4144f0).
            let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
            constructed = true;
        }
        constructed
    }

    /// `DCM2_arc_length_d_node::construct(U, D, E, R)` (0x286670) with the unknown list U, the system dimension
    /// list D (+144), the e node list E (+200), and the system radius list R (+152) of `p`. O(b) in the bonds of the
    /// centre and the circle, plus the callees.
    ///
    /// 1. The depth is the signed maximum of the depths (+272) of g1 and g2 (`pmaxsd`). C is
    ///    `concentric_point(circle, false)` (0x5ffc30). With C, L1 and L2 are `line_through_points(C, g1)` and
    ///    `line_through_points(C, g2)` ([`Self::arc_length_line_through_points`]). With no C,
    ///    `make_concentric_point(D, &c)` (0x5f16b0) gives C, the CONCENTRIC c goes onto the d stack, and L1 and L2
    ///    are null.
    /// 2. For g1 and then g2 with no line: `new_arc_length_line` ([`Self::new_arc_length_line`]), then
    ///    `make_constraint(L, g, COINCIDENT, D, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` and the same for (L, C)
    ///    (0x5f0ff0). The two d nodes go onto the d stack.
    /// 3. +384 = L1 and +392 = L2.
    /// 4. The radius variable (+376): the variable of the first r node of the circle (the list +176 from the head)
    ///    that has one. Else the internal r node (+320): `DCM2_dimension(RADIUS, 0.0, NON_RIGID)`, the r node
    ///    constructor (0x9401d0) at the head of R with the vtable 0xd9fc08, `make_readout` (empty), and slot 51
    ///    (`initialise(0, 1, 0)`). Then its variable g node (0xb7db30) at the head of U and a second
    ///    `initialise_value` (0xb7d8d0).
    /// 5. The internal angle d node (+328): `DCM2_dimension(ANGLE, 0.0, NON_RIGID)` and the d node constructor
    ///    (0x405980) between L1 and L2 at the head of D with the vtable 0xda0180, then `just_constructed` and slot
    ///    51 (`initialise(0, 1, 0)`).
    /// 6. The winding angle g node (+368): a `DCM2_variable` with the byte +131 set, the variable g node constructor
    ///    with the angle d node at the head of U, the vtable 0xda0bf0, and `set_angle` (0xb7dd20). With a start value
    ///    (+352), `set_start_value` of the winding angle (+344), else slot 370 (`initialise_value`).
    /// 7. `create_arc_length_enode(E)` (0x285fe0) gives the e node (+360), its equation (+336), and slot 51 of the e
    ///    node. Then a `DCM2_constraint_loop` if `collect_constraint_loops(2)` is true.
    ///
    /// # Panics
    ///
    /// For the constraint loop of step 7 and for an explicitly rigid equation (task C.1ey), and for the panics of the
    /// measures of the internal r node and of the angle d node.
    pub(crate) fn construct_arc_length(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let unknown = self.partitions[p].unknown;
        let list = self.partitions[p].system_dimensions;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let depth = self.g_nodes[g1].depth.max(self.g_nodes[g2].depth);
        let circle = self.arc_length_circle(d);
        let mut stack = Vec::new();
        let (centre, mut lines) = if let Some(c) = self.concentric_point(circle, false) {
            let lines = [
                self.arc_length_line_through_points(c, g1),
                self.arc_length_line_through_points(c, g2),
            ];
            (c, lines)
        } else {
            let (c, concentric) = self.make_concentric_point_with_d(circle, list);
            stack.push(concentric);
            (c, [None, None])
        };
        for (i, g) in [g1, g2].into_iter().enumerate() {
            if lines[i].is_some() {
                continue;
            }
            let line = self.new_arc_length_line(d, g, circle, depth, unknown);
            stack.push(self.make_constraint(line, g, ConstraintKind::COINCIDENT, list));
            stack.push(self.make_constraint(line, centre, ConstraintKind::COINCIDENT, list));
            lines[i] = Some(line);
        }
        let [Some(l1), Some(l2)] = lines else {
            unreachable!("construct (0x286670) has the two lines after step 2");
        };
        self.arc_lengths
            .get_mut(&d)
            .expect("the class of an arc length d node")
            .lines = [Some(l1), Some(l2)];
        let radius_variable = match self.circle_radius_variable(circle) {
            Some(v) => v,
            None => {
                let radii = self.system_radius_list(p);
                let r = self.insert_r_node(radii, AppPtr::NULL, circle, ConstraintKind::RADIUS, Some(0.0));
                self.arc_lengths.get_mut(&d).expect("the class").radius_node = Some(r);
                self.initialise_r_node(r);
                let v = self.new_internal_variable(unknown, VNode::R(r), false);
                self.radius_variable_initialise_value(v, r);
                v
            }
        };
        self.arc_lengths.get_mut(&d).expect("the class").radius_variable = Some(radius_variable);
        let angle = self.construct_internal_d_node(l1, l2, ConstraintKind::ANGLE, list, Some(0.0));
        self.arc_lengths.get_mut(&d).expect("the class").angle_node = Some(angle);
        self.just_constructed(angle);
        self.initialise_new_d_node(angle);
        let v = self.new_internal_variable(unknown, VNode::D(angle), true);
        let data = self.arc_lengths.get_mut(&d).expect("the class");
        data.angle_variable = Some(v);
        let (has_start, winding) = (data.has_start_value, data.winding_angle);
        if has_start {
            self.set_start_value(v, winding);
        } else {
            self.public_variable_initialise_value(v, angle);
        }
        let e = self.create_arc_length_enode(p, d);
        let data = self.arc_lengths.get_mut(&d).expect("the class");
        data.e_node = Some(e);
        data.equation = Some(e);
        self.initialise_arc_length_e_node(e);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the DCM2_constraint_loop \"arc_length_d_node::construct\" of construct (0x286670) comes with task C.1ey \
             ({} d nodes on the stack)",
            stack.len()
        );
    }

    /// `DCM2_arc_length_d_node::create_arc_length_enode(E)` (0x285fe0): the e node of the arc length equation at the
    /// head of the system e node list E (+200) of `p`. O(t) in the cf nodes of the variables.
    ///
    /// 1. The equation `DCM2_arc_length_equation(data, radius, angle, length, mg)` (0x45d230): the dimension data of
    ///    `d` (slot 40), the variables of the radius (+376) and of the winding angle (+368), and the variable of `d`
    ///    (`DCM2_v_node::variable_g`) or null. Its type is 1 (non-linear) and its flag word is 1. A rigid `d` (bit 0
    ///    of +232) or a `d` with a variable makes the equation explicitly rigid (`make_explicitly_rigid`, 0x45c920:
    ///    the byte +40), which the port keeps in [`ArcLengthD::explicitly_rigid`].
    /// 2. The e node constructor `DCM2_e_node(E, 0.0, equation, mg, gd)` (0x459690), and +280 = `d`.
    /// 3. A `DCM2_alcf_node` (0x58 bytes, vtable 0xda3a98) of the radius variable with the role 1 (+80), then one of
    ///    the winding angle with the role 2, then one of the variable of `d` with the role 0. Each cf node goes to the
    ///    head of the cf list (+344) of its variable and to the top of the stack of the e node (+240).
    /// 4. With the variable of `d`: `DCM2_ap_node::passify` of the cf node of `d` (+128).
    ///
    /// The roles give the residual and the derivatives (refer to [`Self::arc_length_residual`]).
    fn create_arc_length_enode(&mut self, p: Id<Partition>, d: Id<DNode>) -> Id<ENode> {
        let length = self.dimension_variables.get(&d).copied();
        let data = self.arc_lengths[&d];
        let (Some(radius), Some(angle)) = (data.radius_variable, data.angle_variable) else {
            unreachable!("create_arc_length_enode (0x285fe0) comes after the two variables of construct");
        };
        let rigid = self.d_nodes[d].rigid || length.is_some();
        self.arc_lengths.get_mut(&d).expect("the class").explicitly_rigid = rigid;
        let list = self.system_equation_list(p);
        let e = self.insert_e_node_into(
            list,
            Equation {
                kind: EType::NON_LINEAR,
                flags: 1,
                offset: 0.0,
                app: AppPtr::NULL,
                constant: 0.0,
            },
        );
        for v in [Some(radius), Some(angle), length].into_iter().flatten() {
            let cf_stamp = self.next_cf_stamp(v);
            self.e_nodes[e].terms.insert(
                0,
                Term {
                    variable: v,
                    app: AppPtr::NULL,
                    value: 0.0,
                    offset: 0.0,
                    fixed: false,
                    passive: false,
                    component: None,
                    cf_stamp,
                },
            );
            self.public_variable_mut(v).equations.insert(0, e);
        }
        if let Some(v) = length {
            self.set_dimension_cf_passive(v, true);
        }
        e
    }

    /// Slot 51 of the e node of an arc length (`DCM2_e_node::initialise(0, 1, 0)`, 0x45bcf0): the dword +272 becomes
    /// 0, `DCM2_v_node::activate(1)`, each cf node of the stack becomes active, then the status steps of
    /// `DCM2_v_node::initialise` (0xb85c00), and `set_rigid_flag(i_am_rigid())`. O(t) in the terms.
    ///
    /// # Panics
    ///
    /// For an explicitly rigid equation: the rigid flag of the e node (`i_am_rigid`, 0x45a820) comes with task C.1ey.
    fn initialise_arc_length_e_node(&mut self, e: Id<ENode>) {
        let d = self.arc_length_of_e(e).expect("the e node of an arc length");
        assert!(
            !self.arc_lengths[&d].explicitly_rigid,
            "the rigid flag (i_am_rigid, 0x45a820) of the explicitly rigid equation of an arc length comes with task \
             C.1ey"
        );
        for index in 0..self.e_nodes[e].terms.len() {
            self.set_term_cf_passive(e, index, false);
        }
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        let node = &mut self.e_nodes[e];
        node.stored_status = [node.s_status[k]; 2];
        node.s_status = [UNRESOLVED; 3];
        if iteration == 1 {
            node.previous_status = [node.status; 2];
        }
    }

    /// The arc length d node of the e node `e` (e node +280), or `None` for an e node of a different kind. O(a) in the
    /// arc length d nodes.
    #[must_use]
    pub fn arc_length_of_e(&self, e: Id<ENode>) -> Option<Id<DNode>> {
        self.arc_lengths
            .iter()
            .find_map(|(&d, data)| (data.e_node == Some(e)).then_some(d))
    }

    /// `DCM2_arc_length_equation::residual(&r)` (0x45cfb0) of the e node of the arc length `d`: L − R·θ, with R the
    /// value of the radius variable (+56 of the equation), θ the value of the winding angle (+72, slot 24
    /// `angle_value`), and L the value of the variable of `d` (+64) or else the value of the dimension data of `d`
    /// (+48, 0x384310). Each variable gives `DCM2_variable::value(true)` in the present state. The result is always a
    /// success, with no offset. O(1).
    #[must_use]
    pub fn arc_length_residual(&self, d: Id<DNode>) -> f64 {
        let state = self.globals.apply_state;
        let data = &self.arc_lengths[&d];
        let value = |v: Option<Id<GNode>>| {
            self.public_variable(v.expect("a variable of the equation"))
                .value_in(state)
        };
        let length = match self.dimension_variables.get(&d) {
            Some(&v) => value(Some(v)),
            None => self.d_nodes[d].data.value(),
        };
        let radius = value(data.radius_variable);
        let angle = value(data.angle_variable);
        length - radius * angle
    }

    /// `DCM2_alcf_node::derivative_value(&x)` (0x2d45d0) of the term of the variable `v` in the e node of the arc
    /// length `d`: 1.0 for the variable of `d` (the role 0), −θ for the radius (the role 1, slot 24 `angle_value`),
    /// and −R for the winding angle (the role 2). O(1).
    #[must_use]
    pub fn arc_length_derivative(&self, d: Id<DNode>, v: Id<GNode>) -> f64 {
        let state = self.globals.apply_state;
        let data = &self.arc_lengths[&d];
        let value = |v: Option<Id<GNode>>| {
            self.public_variable(v.expect("a variable of the equation"))
                .value_in(state)
        };
        if Some(v) == data.radius_variable {
            -value(data.angle_variable)
        } else if Some(v) == data.angle_variable {
            -value(data.radius_variable)
        } else {
            1.0
        }
    }

    /// `line_through_points(C, P)` (0x2836a0, anonymous namespace): the first line L with an active COINCIDENT to C
    /// (the active bonds of C from the head) that has an active COINCIDENT to P, and whose direction (slot 172,
    /// `direction(true, true)`) has a scalar product more than 0 with P − C (slot 169, `value(true)`). Else `None`.
    /// O(b²) in the bonds of C and of its lines.
    fn arc_length_line_through_points(&self, centre: Id<GNode>, point: Id<GNode>) -> Option<Id<GNode>> {
        let view = self.bond_globals().view;
        let coincident = |s: &Self, h| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::COINCIDENT;
        for h in self.active_bonds(centre) {
            let line = self.other_node(h);
            if !coincident(self, h) || self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for k in self.active_bonds(line) {
                if !coincident(self, k) || self.other_node(k) != point {
                    continue;
                }
                let direction = self.bond_geometry(line).direction(&view);
                let v = self.bond_geometry(point).value(&view) - self.bond_geometry(centre).value(&view);
                if direction.dot(v) > 0.0 {
                    return Some(line);
                }
            }
        }
        None
    }

    /// `new_arc_length_line(d, P, circle, depth, U, gd, mg)` (0x286500, static): a free internal line through P with
    /// the direction P − c, with P and c the values (slot 169, `value(true)`) of the point and of the circle. The
    /// direction is not normalised. O(1).
    ///
    /// The steps are the steps of `DCM2_new_internal_line` (`System::new_internal_line`): the `DCM2_line(P, P − c)`
    /// constructor, the g node constructor (a6 = 1) at the head of U, `DCM2_g_node::initialise`, and the depth
    /// (+272). Then the object `DCM2_ig_arc_length_line` {d, circle, P} at +336 and `store_in_cache`.
    fn new_arc_length_line(
        &mut self,
        d: Id<DNode>,
        point: Id<GNode>,
        circle: Id<GNode>,
        depth: i32,
        unknown: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let view = self.bond_globals().view;
        let p = self.bond_geometry(point).value(&view);
        let c = self.bond_geometry(circle).value(&view);
        let line = self.new_internal_line(p - c, p, depth, unknown);
        self.g_nodes[line].arc_length_line = Some(ArcLengthLine {
            d_node: d,
            circle,
            point,
        });
        line
    }

    /// The radius variable of a circle in `construct` (0x286670): `variable_g` of `radius_node` of each radius bond
    /// of the list +176 from the head, also a passive bond. The first variable is the result. O(r) in the bonds.
    fn circle_radius_variable(&self, circle: Id<GNode>) -> Option<Id<GNode>> {
        let list = self.g_nodes[circle].radius_bonds?;
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .find_map(|h| self.r_nodes[self.radius_bonds[h].r_node].variable)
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
    #[should_panic(expected = "DCM2_arc_length_d_node::measured_value (0x284ab0, slot 92 of an ARC_LENGTH d node)")]
    fn a_base_function_stops_at_an_override() {
        let (s, _, d) = system(3.0);
        s.stop_at_override(d, 42);
        s.stop_at_override(d, 92);
    }

    #[test]
    fn the_erase_takes_the_arc_length_from_its_three_geometries() {
        let (mut s, g, d) = system(3.0);
        s.erase_d_node(d);
        assert!(s.arc_lengths.is_empty());
        for &x in &g {
            assert!(s.g_nodes[x].app_d_nodes.is_empty(), "the g node {x:?}");
        }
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
    fn two_fixed_points_on_a_fixed_circle_get_the_construction() {
        let (mut s, g, d) = system(3.0);
        for &x in &g {
            s.fix(x);
        }
        let main = s.main;
        assert!(
            s.process_arc_length_dimensions(main),
            "the arc length gets its construction"
        );
        assert_eq!(s.d_status(d), 14, "slot 58 prunes the arc length d node");
        assert!(s.bonds[s.d_nodes[d].bonds[0]].passive);
        let data = s.arc_lengths[&d];
        let e = data.e_node.expect("the e node of the arc length equation");
        assert_eq!(s.system_e_nodes(main), vec![e]);
        assert_eq!(s.arc_length_of_e(e), Some(d));
        // The terms from the newest: the winding angle (role 2) and then the radius (role 1).
        let terms: Vec<_> = s.e_nodes[e].terms.iter().map(|t| t.variable).collect();
        assert_eq!(terms, vec![data.angle_variable.unwrap(), data.radius_variable.unwrap()]);
        // L − R·θ with L = 1.5, R = 2, and θ = 3π/2, and the derivatives −θ and −R.
        let theta = s.public_variable(data.angle_variable.unwrap()).start;
        assert_eq!(s.nl_residual(e), (true, 1.5 - 2.0 * theta));
        assert_eq!(s.cf_derivative_value(e, data.radius_variable.unwrap()), Some(-theta));
        assert_eq!(s.cf_derivative_value(e, data.angle_variable.unwrap()), Some(-2.0));
        let [Some(l1), Some(l2)] = data.lines else {
            panic!("the construction has two lines");
        };
        for (line, point) in [(l1, g[0]), (l2, g[1])] {
            assert_eq!(s.g_nodes[line].arc_length_line.map(|x| x.point), Some(point));
        }
        // The circle has no concentric point: make_concentric_point gives the centre.
        let centre = s.concentric_point(g[2], false).expect("the new centre");
        assert_ne!(centre, g[0]);
        // The directions (0, 2) and (2, 0) give atan2(−4, 0) + 2π.
        let angle = data.angle_variable.expect("the winding angle g node");
        let expected = -std::f64::consts::FRAC_PI_2 + std::f64::consts::TAU;
        assert_eq!(s.public_variable(angle).start.to_bits(), expected.to_bits());
        let radius = data.radius_variable.expect("the radius variable");
        assert_eq!(s.public_variable(radius).start.to_bits(), 2.0_f64.to_bits());
        assert!(data.radius_node.is_some(), "the circle has no r node with a variable");
        assert_eq!(s.d_nodes[data.angle_node.expect("the angle d node")].kind.0, 1);
    }
}
