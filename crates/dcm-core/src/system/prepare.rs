//! The preparation stage of a partition solve (notes sections 26, 27.6, 31, 94.3, 110.2, 110.7, and 113).
//!
//! `DCM2_idimension_system::evaluate` (0x64f570) calls `prepare(1)` (0x6413f0), and the full path of `prepare`
//! calls `initialise_nodes` (0x640540). This module ports these functions for the slice: points, lines, and
//! circles, fixed and free nodes, one partition, and the options that the application does not change.
//!
//! The comments give the condition that makes each call of the original a no-op for the slice.

use d3u::geom::Vec2;

use dcm_frustum::app::Application;

use super::no_cache::LineRead;
use super::nodes::{DNode, FixedState, GNode, RNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_all, move_to_list, nodes_of};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::resolve::s_index::SIndex;

/// The factor 0.2 of the linear accuracy of the partition constructor (the double at 0xb89f20).
const ACCURACY_FACTOR: f64 = 0.2;
/// The factor 5.0 of `initialise_accuracies` (the double at 0xb8fa10).
const BOX_FACTOR: f64 = 5.0;
/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The key of option 17703 (`FDCM_OPKEY_STATUSES_MODE`).
const STATUSES_MODE: i32 = 17703;
/// The internal status `UNRESOLVED`, which `initialise` writes with `set_status(1, false)`.
const UNRESOLVED: i32 = 1;
/// The type bits of the four set types (`0x4000380`).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The counters of the global data: `DCM2_global_data` (0x138 bytes at partition +2400).
///
/// `DCM2_global_data::zero` (0x5a6160) writes 0 into all of them. The port has each counter of `count_geometry`
/// (0x5a6230) and of `count_dimension` (0x5a62e0). A text search of the decompiled functions found two functions
/// that decrease a counter: `DCM2_midpt_star::remove_all` (0x6e56d0, +92) and `DCM2_t_node::erase` (0xb02470, +148
/// and +152). The port has no port of the two functions. The search did not find all forms of the decrement, thus
/// other decrements are possible (task B.5, open).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct GlobalData {
    /// The count of the fixed g nodes (+0)
    pub fixed: i32,
    /// The count of the frozen g nodes (+4)
    pub frozen: i32,
    /// The count of the variable g nodes (+8): `DCM2_variable_g_node::initialise` (0xb7f7f0) adds 1 after the base
    /// function. `activate` does not count a variable, thus the count of `prepare_balance` stays 0. Measured with a
    /// `gdb` watchpoint in the ineq session 2314: only that initialise and `zero` write +8.
    pub variables: i32,
    /// The count of the circles (+12): `count_geometry` (0x5a6230) for the type 2
    pub circles: i32,
    /// The count of the nodes with a resolving bias that is not kind 1 (+160)
    pub biased: i32,
    /// The count of the linear inequality e nodes (+208): `DCM2_linear_inequality_e_node::initialise` (0x65bd70) adds
    /// 1, and its destructor (0x65b0c0) subtracts 1
    pub linear_inequalities: i32,
    /// The index of the active types table (+216)
    pub types_table: i32,
    /// The alignment counters (+172 to +184): `set_alignment` (0x3ff6b0) adds to them, and `zero` clears them
    pub alignments: super::AlignmentCounts,
    /// The count of the SYMMETRIC constraints (+52): `count_dimension` (0x5a62e0) for the type 9. The slice has
    /// none.
    pub symmetric: i32,
    /// The count of the PATTERNED constraints (+80): `count_dimension` for the type 16. The slice has none.
    pub patterned: i32,
    /// The count of the 2D pattern geometries (+84): `count_geometry` (0x5a6230) for the type 25
    pub patterns: i32,
    /// The count of the constraints of the type 30 (+168): `count_dimension` for the type 30. The slice has none.
    pub type_30: i32,
    /// The count of the DISTANCE constraints (+40): `count_dimension` for the type 0
    pub distances: i32,
    /// The count of the TANGENT constraints (+44): `count_dimension` for the type 7. `prune_parallel_profiles`
    /// (0xa30f00) reads it.
    pub tangents: i32,
    /// The count of the PARALLEL and PERPENDICULAR constraints (+48): `count_dimension` for the types 4 and 5
    pub parallels: i32,
    /// The count of the active star d nodes of the type 48 (`MIDSTAR_CEN`, +92): `count_dimension` for the type 48.
    /// The activate of each star d node of a midpoint star counts it.
    pub midstar_centres: i32,
    /// The count of the linear pattern geometries (+188): `count_geometry` for the type 16
    pub linear_patterns: i32,
    /// The count of the circular pattern geometries (+192): `count_geometry` for the type 17
    pub circular_patterns: i32,
    /// The count of the ellipses (+16): `count_geometry` for the type 3
    pub ellipses: i32,
    /// The count of the relative transform geometries (+164): `count_geometry` for the type 26
    pub relative_transforms: i32,
    /// The sum of the two t node counts (+148 and +152). Only `DCM2_t_node::activate` (0xafefb0),
    /// `DCM2_t_node::initialise` (0xb02580), and `DCM2_t_node::erase` (0xb02470) change them. The port makes no t
    /// node, thus the sum stays 0.
    pub t_nodes: i32,
    /// The count of the splines (+28): `count_geometry` for the type 5. The steps of the splines in `prepare` and in
    /// the pre-process return at once if it is 0.
    pub splines: i32,
    /// The count of the parametric curves (+20): `count_geometry` for the type 4
    pub parametrics: i32,
    /// The count of the copy nodes (+24): `DCM2_copy_g_node::initialise` (0x31db00) and `activate` (0x31db10) add 1
    /// before the base function
    pub copies: i32,
    /// The count of the conics (+32): `count_geometry` for the type 6
    pub conics: i32,
    /// The count of the offset curves (+36): `count_geometry` for the types 18 to 21
    pub offsets: i32,
    /// The count of the scalable sets (+104): `count_geometry` for the type 7
    pub scalable_sets: i32,
    /// The count of the uni-scalable sets (+108): `count_geometry` for the type 8
    pub uni_scalable_sets: i32,
    /// The count of the bi-scalable sets (+112): `count_geometry` for the type 9
    pub bi_scalable_sets: i32,
    /// The count of the sets (+116): `count_geometry` for the type 10
    pub sets: i32,
    /// The count of the loop hub nodes of a 2D pattern (+120): `count_geometry` for the type 24
    pub loop_hubs: i32,
    /// The count of the distance sizes (+212): `count_geometry` for the type 11
    pub distance_sizes: i32,
    /// The count of the EQUAL_RADIUS constraints (+56): `count_dimension` for the type 12
    pub equal_radii: i32,
    /// The count of the EQUAL_DISTANCE constraints (+60): `count_dimension` for the type 13
    pub equal_distances: i32,
    /// The count of the EQUAL_ANGLE constraints (+64): `count_dimension` for the type 67
    pub equal_angles: i32,
    /// The count of the EQUAL_PARAMETER constraints (+68): `count_dimension` for the type 17
    pub equal_parameters: i32,
    /// The count of the EQUAL_T constraints (+72): `count_dimension` for the type 72
    pub equal_ts: i32,
    /// The count of the constraints of equal derivatives (+76): `count_dimension` for the types 19 to 22 and 36
    pub equal_derivatives: i32,
    /// The count of the NORMAL constraints (+96): `count_dimension` for the type 18
    pub normals: i32,
    /// The count of the ARC_LENGTH constraints (+100): `count_dimension` for the type 31
    pub arc_lengths: i32,
    /// The count of the lock constraints (+196): `count_dimension` for the types 32 to 34
    pub locks: i32,
    /// The count of the CURVE_LENGTH constraints (+200): `count_dimension` for the type 25
    pub curve_lengths: i32,
    /// The p node counters (+136, +140, +144) of `DCM2_p_node::initialise` (0x856fd0). Refer to
    /// [`super::p_node::PNodeCounts`].
    pub p_nodes: super::p_node::PNodeCounts,
}

impl GlobalData {
    /// `DCM2_global_data::zero()` (0x5a6160).
    pub fn zero(&mut self) {
        *self = Self::default();
    }

    /// `DCM2_global_data::count_geometry(type)` (0x5a6230): add 1 to the counter of the type. O(1).
    ///
    /// | Type | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 16 | 17 | 18 to 21 | 24 | 25 | 26 |
    /// |---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
    /// | Offset | +12 | +16 | +20 | +28 | +32 | +104 | +108 | +112 | +116 | +212 | +188 | +192 | +36 | +120 | +84 | +164 |
    ///
    /// The other types, for example a point and a line, count nothing. The offsets of a parametric curve, of a conic,
    /// and of a spline (18, 20, and 21) count at +36, as the offset of an ellipse (19).
    pub fn count_geometry(&mut self, kind: GeometryKind) {
        let counter = match kind.0 {
            2 => &mut self.circles,
            3 => &mut self.ellipses,
            4 => &mut self.parametrics,
            5 => &mut self.splines,
            6 => &mut self.conics,
            7 => &mut self.scalable_sets,
            8 => &mut self.uni_scalable_sets,
            9 => &mut self.bi_scalable_sets,
            10 => &mut self.sets,
            11 => &mut self.distance_sizes,
            16 => &mut self.linear_patterns,
            17 => &mut self.circular_patterns,
            18..=21 => &mut self.offsets,
            24 => &mut self.loop_hubs,
            25 => &mut self.patterns,
            26 => &mut self.relative_transforms,
            _ => return,
        };
        *counter += 1;
    }

    /// `DCM2_global_data::count_dimension(type)` (0x5a62e0): add 1 to the counter of the type. O(1).
    ///
    /// | Type | 0 | 4, 5 | 7 | 9 | 12 | 13 | 16 | 17 | 18 | 19 to 22, 36 | 25 | 30 | 31 | 32 to 34 | 48 | 67 | 72 |
    /// |---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
    /// | Offset | +40 | +48 | +44 | +52 | +56 | +60 | +80 | +68 | +96 | +76 | +200 | +168 | +100 | +196 | +92 | +64 | +72 |
    ///
    /// The other types, for example 1, 2, 3, and 6, count nothing. `add_d` stops only for the types 18 to 22 and 36.
    pub fn count_dimension(&mut self, kind: i32) {
        match kind {
            0 => self.distances += 1,
            4 | 5 => self.parallels += 1,
            7 => self.tangents += 1,
            9 => self.symmetric += 1,
            12 => self.equal_radii += 1,
            13 => self.equal_distances += 1,
            16 => self.patterned += 1,
            17 => self.equal_parameters += 1,
            18 => self.normals += 1,
            19..=22 | 36 => self.equal_derivatives += 1,
            25 => self.curve_lengths += 1,
            30 => self.type_30 += 1,
            31 => self.arc_lengths += 1,
            32..=34 => self.locks += 1,
            48 => self.midstar_centres += 1,
            67 => self.equal_angles += 1,
            72 => self.equal_ts += 1,
            _ => {}
        }
    }
}

/// `minsd a, b`: `a` if `a < b`, else `b`. A NaN operand gives `b`.
#[must_use]
pub(crate) fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// `maxsd a, b`: `a` if `a > b`, else `b`. A NaN operand gives `b`.
#[must_use]
pub(crate) fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// An axis-aligned box: `D3U_box2` (xmin +0, xmax +8, ymin +16, ymax +24, the set byte +32).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Box2 {
    /// The minimum x (+0)
    pub xmin: f64,
    /// The maximum x (+8)
    pub xmax: f64,
    /// The minimum y (+16)
    pub ymin: f64,
    /// The maximum y (+24)
    pub ymax: f64,
    /// The set byte (+32): `add` sets it
    pub set: bool,
}

impl Box2 {
    /// The box of `unset_box` (0xb5a1e0): the 32 bytes at 0xbaad70 give (1e6, −1e6, 1e6, −1e6).
    pub const UNSET: Self = Self {
        xmin: 1.0e6,
        xmax: -1.0e6,
        ymin: 1.0e6,
        ymax: -1.0e6,
        set: false,
    };

    /// `D3U_box2::unset_box()` (0xb5a1e0).
    pub fn unset(&mut self) {
        *self = Self::UNSET;
    }

    /// `D3U_box2::add(const D3U_vec2 &)` (0xb5a360): the set byte, then `minsd` and `maxsd` with the point as the
    /// second operand. Thus a NaN coordinate of the box becomes the coordinate of the next point.
    pub fn add(&mut self, p: Vec2) {
        self.set = true;
        self.xmin = minsd(self.xmin, p.x);
        self.ymin = minsd(self.ymin, p.y);
        self.xmax = maxsd(self.xmax, p.x);
        self.ymax = maxsd(self.ymax, p.y);
    }

    /// `D3U_box2::max_side()` (0xb5a610): `maxsd(xmax − xmin, ymax − ymin)`.
    #[must_use]
    pub fn max_side(&self) -> f64 {
        maxsd(self.xmax - self.xmin, self.ymax - self.ymin)
    }
}

impl<F: Application> System<F> {
    /// Apply the transform of the apply-transforms state to a position: the `value(true)` reads of the point
    /// (0x5b7620), the line base point (0x5b76c0), and the circle centre (0x5b7750), through
    /// `DCM2_geometry::apply_transform_to` (0x5b6f50).
    ///
    /// The state 0 gives the cached position. Else the read of `DCM2_geometry::transform` applies with the
    /// tolerance E (manager globals +104), unless it is exactly the identity: the rotation (1, 0), no offsets, no
    /// translation, and a scale of the kind 0 or whose slot 15 (`v_am_i_identity`, [`Scale::is_exact_identity`])
    /// gives `true`. The "no cache" switch (manager globals byte +146) is 0, thus the frustum path does not occur.
    ///
    /// [`Scale::is_exact_identity`]: crate::model::transform::Scale::is_exact_identity
    pub(crate) fn transformed_position(&self, g: Id<GNode>, p: Vec2) -> Vec2 {
        let state = self.globals.apply_state;
        if state.0 == 0 {
            return p;
        }
        let r = &self.globals.resolutions;
        let t = self.geometry(g).slots.read(state, r.angular, r.relative);
        let exact = t.c == 1.0 && t.s == 0.0 && t.offset_1 == 0.0 && t.offset_2 == 0.0 && t.tx == 0.0 && t.ty == 0.0;
        if exact && t.scale.is_exact_identity() {
            return p;
        }
        t.apply_with_tolerance(p, r.relative)
    }

    /// Apply the offset 1 of the transform of the apply-transforms state to a radius: `DCM2_circle::circle_radius(true)`
    /// (0x5b8b40) and `DCM2_geometry::apply_tr_offset_1_to` (0x5b86d0). A nonzero offset adds to the radius.
    pub(crate) fn transformed_radius(&self, g: Id<GNode>, radius: f64) -> f64 {
        let state = self.globals.apply_state;
        if state.0 == 0 {
            return radius;
        }
        let r = &self.globals.resolutions;
        let t = self.geometry(g).slots.read(state, r.angular, r.relative);
        if t.offset_1 != 0.0 { t.offset_1 + radius } else { radius }
    }

    /// Add the geometry of one node to a box: `DCM2_g_node::box_geometry(box, true)` (slot 251, 0x591a40) and
    /// `DCM2_gm_box` (0x5bf330).
    ///
    /// A point adds slot 50 (`point_value(true)`). A line adds slot 51 (`line_base_point(true)`). A circle adds
    /// centre + (r, r), then centre − (r, r), with slot 53 and slot 54. A node that is not a geometry adds nothing.
    /// The line with no cache of a part child calls `line_point` (0x5bf5f9).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point, a line, or a circle (tasks B.3, B.4, and B.5).
    pub(crate) fn box_node(&self, g: Id<GNode>, b: &mut Box2) {
        if self.is_public_variable(g) {
            self.box_public_variable(g, b);
            return;
        }
        let geometry = self.geometry(g);
        if geometry.is_not_geometry() {
            return;
        }
        if let Some(data) = geometry.pattern {
            // The type 16 adds nothing. The type 17 adds slot 95, `pattern_centre(true)` (0x5b77e0).
            if geometry.kind == GeometryKind::CIRCULAR_PATTERN {
                b.add(self.transformed_position(g, data.axis));
            }
            return;
        }
        if geometry.pattern_2d.is_some()
            || geometry.relative_transform.is_some()
            || geometry.type_bit & SET_TYPE_BITS != 0
        {
            // `DCM2_gm_box` (0x5bf330) has no case for the sets (7 thru 10) and the types 25 and 26: the default case
            // adds nothing.
            return;
        }
        if geometry.kind == GeometryKind::OFFSET_ELLIPSE {
            self.box_offset(g, b);
            return;
        }
        if crate::construct::spline_root::is_offset_curve(geometry.kind) {
            self.box_offset_curve(g, b);
            return;
        }
        match self.read_value(g) {
            Some(GeometryValue::Point { position }) => b.add(self.transformed_position(g, position)),
            Some(GeometryValue::Line { point, .. }) => {
                self.record_line_reads(g, &[LineRead::Point]);
                b.add(self.transformed_position(g, point));
            }
            Some(GeometryValue::Circle { centre, radius }) => {
                let c = self.transformed_position(g, centre);
                let r = self.transformed_radius(g, radius);
                b.add(Vec2::new(c.x + r, c.y + r));
                b.add(Vec2::new(c.x - r, c.y - r));
            }
            Some(GeometryValue::Spline) => self.box_spline(g, b),
            Some(GeometryValue::Conic) => self.box_conic(g, b),
            Some(GeometryValue::Parametric) => self.box_parametric_curve(g, b),
            Some(GeometryValue::RelativeTransform { .. }) => {
                panic!("DCM2_gm_box (0x5bf330) of a relative transform comes with task B.4")
            }
            // The case 3 of `DCM2_gm_box`: the centre (slot 55), then r = (a, a), or (b, b) if b > a (slots 57 and 58
            // with `true`). Then c + r and c − r.
            Some(GeometryValue::Ellipse { .. }) if geometry.kind == GeometryKind::ELLIPSE => {
                let (e, ctx) = (self.bond_geometry(g), self.bond_globals().view);
                let c = e.ellipse_centre(&ctx, true);
                let a = e.ellipse_major_radius(&ctx, true);
                let minor = e.ellipse_minor_radius(&ctx, true);
                let r = if minor > a { minor } else { a };
                b.add(Vec2::new(c.x + r, c.y + r));
                b.add(Vec2::new(c.x - r, c.y - r));
            }
            Some(GeometryValue::Pattern { .. } | GeometryValue::Ellipse { .. } | GeometryValue::Pattern2d { .. })
            | None => panic!(
                "the box of the geometry type {} comes with tasks B.3, B.4, and B.5",
                geometry.kind.0
            ),
        }
    }

    /// `DCM2_g_node_list::box_geometry(box, true)` (0x72c080) on the unknown list of a partition, from the head.
    /// O(n).
    ///
    /// A node for which slot 55 (`system(false)`) is true adds nothing: for the slice, an internal geometry. After a
    /// set g node, the function runs on its member list (slot 26).
    fn box_geometry(&self, p: Id<super::Partition>, b: &mut Box2) {
        let unknown = self.partitions[p].unknown;
        self.box_g_list(unknown, b);
    }

    /// The body of `DCM2_g_node_list::box_geometry(box, true)` (0x72c080) on one g list. O(n) in the nodes and the
    /// members.
    pub(crate) fn box_g_list(&self, list: Id<NodeList<GNode>>, b: &mut Box2) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.system_node(g) {
                continue;
            }
            self.box_node(g, b);
            if let Some(data) = self.g_nodes[g].app_set.as_deref() {
                self.box_g_list(data.members, b);
            }
        }
    }

    /// `DCM2_idimension_system::initialise_accuracies(bool)` (0x63bce0): the linear accuracy (g2 globals +88) and
    /// the incremental accuracy (g2 globals +96) from the model box. The argument has no effect. O(n).
    ///
    /// The box gets the origin, then the geometry of the unknown list. With L, A, and E of the manager globals:
    ///
    /// - An empty box: +88 = ((E·L)·0.2)/A and +96 = +88.
    /// - Else, with m = `max_side`: if m > L, +88 = (m·E)·5.0. Then +96 = +88 if (L/A) > m·5.0, else (L/A)·E.
    /// - If m ≤ L or m is NaN, the two values do not change. They keep the values of the previous solve.
    ///
    /// The decompiled text loses the result of `max_side`. This port follows the disassembly (0x63bd90 thru
    /// 0x63be07).
    pub fn initialise_accuracies(&mut self, p: Id<super::Partition>) {
        let mut b = self.globals.model_box;
        b.unset();
        b.add(Vec2::ZERO);
        self.box_geometry(p, &mut b);
        self.globals.model_box = b;
        let r = self.globals.resolutions;
        if !b.set {
            self.globals.linear_accuracy = ((r.relative * r.linear) * ACCURACY_FACTOR) / r.angular;
            self.globals.incremental_accuracy = self.globals.linear_accuracy;
            return;
        }
        let m = b.max_side();
        if m > r.linear {
            self.globals.linear_accuracy = (m * r.relative) * BOX_FACTOR;
            let ratio = r.linear / r.angular;
            self.globals.incremental_accuracy = if crate::branch::jbe(ratio, m * BOX_FACTOR) {
                ratio * r.relative
            } else {
                self.globals.linear_accuracy
            };
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::initialise()` (slot 194, 0x5fa9b0) for a geometry node of the slice (notes sections 93.5,
    /// 110.2, and 113.2).
    ///
    /// `DCM2_roots::reset` (0x948130, decompiled line 74) makes the roots vector [0], writes +40 = 0 and the byte
    /// +48 = 1. Thus `DCM2_roots::current` and the root number become 0.
    /// `set_s_index_by_value(0.0)` (0x901ee0, line 84) writes the value 0.0 and the case of `set_case_from_value`,
    /// which is 2 for 0.0.
    ///
    /// The fields that the port does not keep: geometry +372 bit 4 (`set_being_moved(false)`), +276, +296 to
    /// +311, +328, +336, +360, +376, +448 (−1), +456 (−1.0), and +464. The node data (slot 45, 0x5de470) writes its +16 = 0 and its +24 = `my_set`,
    /// which is null for a partition list. A node of the slice has no p nodes. `modify_type_classes` (0xb32240)
    /// is true only if the types table has the status 1. Interpretation, not read: no writer of 1 runs before
    /// `initialise_nodes`, thus `create_new_type_classes` does not run.
    pub(crate) fn initialise_g_node(&mut self, p: Id<Partition>, g: Id<GNode>) {
        if self.g_nodes[g].pattern.is_some() {
            // Slot 194 of a pattern node is its own function (0x79f7b0, 0x79f910).
            self.initialise_pattern_node(p, g);
            return;
        }
        if self.g_nodes[g].pattern_2d.is_some() {
            // Slot 194 of a 2D pattern node is its own function (0x7a5fd0).
            self.initialise_pattern_2d_node(p, g);
            return;
        }
        if self.g_nodes[g].relative_transform.is_some() {
            // Slot 194 of a relative transform node is its own function (0x94b980).
            self.initialise_relative_transform_node(p, g);
            return;
        }
        if self.g_nodes[g].t_node.is_some() {
            // Slot 194 of `DCM2_t_node` and `DCM2_llt_node` is `DCM2_t_node::initialise` (0xb02580).
            self.initialise_t_node(p, g);
            return;
        }
        if self.g_nodes[g].value_node.is_some() {
            // Slot 194 of a scalar value and of a t value is `DCM2_scalar_value_g_node::initialise` (0x952a30).
            self.initialise_value_g_node(p, g);
            return;
        }
        if let Some(data) = self.g_nodes[g].app_set.as_deref_mut() {
            // `DCM2_set_g_node::initialise` (0x961d80): +528 = 0, then the base function.
            data.unmovable = 0;
        }
        if self.is_external_equal_dist(g) {
            // Slot 194 of a size is its own function (0x4bf440).
            self.initialise_external_equal_dist(p, g);
            return;
        }
        if self.g_nodes[g].copy_of.is_some() {
            // `DCM2_copy_g_node::initialise` (0x31db00) counts the copy (+24) before the base function. Slot 200 of the
            // copy geometry in the base function (`DCM2_parametric::update_bounds`) keeps the handler of
            // `copy_update_bounds` of the last cache update, with no callback.
            self.partitions[p].global_data.copies += 1;
        }
        self.initialise_base_g_node(p, g);
        if self.is_variable_g(g) {
            // `DCM2_variable_g_node::initialise` (0xb7f7f0) counts the variable (+8) after the base function.
            self.partitions[p].global_data.variables += 1;
        }
    }

    /// The body of `DCM2_g_node::initialise()` (slot 194, 0x5fa9b0): refer to [`Self::initialise_g_node`]. The
    /// initialise of a pattern node calls it first. O(1).
    pub(crate) fn initialise_base_g_node(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let last_command = self.partitions[p].last_command;
        let iteration = self.solve_iteration;
        let node = &mut self.g_nodes[g];
        if !self.geometries[node.geometry].is_not_geometry() {
            // Slot 25 (`delete_rigid`, 0x5b0ae0) deletes +336 and +344. Slot 200 (`update_bounds`, 0x274420) is empty.
            self.geometries[node.geometry].slots.rigid = None;
            self.geometries[node.geometry].slots.rigid_copy = None;
        }
        node.t_status = [TStatus::Exact; 6];
        // `DCM2_s_node::set_status_slots_from_current` (0x9d6530): the slot of the state goes into each slot.
        node.s_status = [node.s_status[k]; 3];
        node.stored_status = [node.s_status[k]; 2];
        if iteration == 1 {
            node.previous_status = [node.status; 2];
            node.previous_underdefined = [node.underdefined; 2];
        }
        (node.status, node.underdefined) = match node.fixed {
            FixedState::FIXED => (1, 0),
            FixedState::FROZEN => (2, 0),
            _ => (0, -1),
        };
        // Slot 29 (`set_status(1, false)`, 0x930f20), then slot 33 (`copy_status_to_computing_slots`, 0x9d6590).
        node.s_status[k] = UNRESOLVED;
        node.s_status = [node.s_status[k]; 3];
        node.root_number = 0;
        node.root_combinations = None;
        node.resolvable_type = 0;
        node.depth = -1;
        // The decompiled lines 67 and 70: the graph depth (+448) and its key (+456).
        node.graph_depth = -1;
        node.graph_key = -1.0;
        node.array_index = -1;
        // `set_s_index_by_value(0.0)` (0x901ee0) also sets bit 29 of +488. The mask of +488 that follows clears it.
        let mut s = SIndex {
            value: 0.0,
            case: node.s_index_case,
        };
        s.set_case_from_value();
        (node.s_index, node.s_index_case) = (s.value, s.case);
        node.heap_key = 0.0;
        node.sequence = -1;
        // The drag data at +328 goes (decompiled lines 65 thru 73).
        node.drag = None;
        node.flags &= 0x8_0000;
        if last_command != 4 {
            node.flags_492 &= !4;
        }
        // The decompiled lines 113 thru 120: the dependee solver (+368) goes, and +368 becomes null.
        if let Some(solver) = self.g_nodes[g].dependee_solver.take() {
            self.drop_dependee_solver(solver);
        }
        let node = &self.g_nodes[g];
        let (kind, fixed) = (self.geometries[node.geometry].kind, node.fixed);
        let data = &mut self.partitions[p].global_data;
        data.count_geometry(kind);
        match fixed {
            FixedState::FIXED => data.fixed += 1,
            FixedState::FROZEN => data.frozen += 1,
            _ => {}
        }
        self.initialise_p_nodes_of_g(g);
        // The node data initialise (slot 45): the spline node data and the conic node data have their own function.
        if self.geometry(g).spline.is_some() {
            self.initialise_spline(g);
        }
        if self.geometry(g).conic.is_some() {
            self.initialise_conic(g);
        }
    }

    /// `DCM2_d_node::initialise(a1, true, false)` (slot 51, 0x414740) with `DCM2_v_node::initialise` (0xb85c00): the
    /// statuses and the flag word +296 of a dimension node.
    ///
    /// The status 1 goes into the slot of the state and then into each slot. With manager +2224 = 1, the two
    /// previous statuses get the current status. The flag word starts at 0, or at 4 for two g nodes of one offset tree,
    /// and the rules of `set_identity` (0x400e90) and of the types 0, 2, and 43 set bit 0 and bit 8 again.
    ///
    /// Then slot 52 (`activate(true)`, 0x414b30), which activates the two bonds again, and slot 258
    /// (`set_alignment(null)`, decompiled lines 68 and 69). The resolve of a solve with a fixed end makes a bond
    /// passive, and only slot 52 makes it active again.
    ///
    /// Open (not ported): `DCM2_dimension_data::initialise(g2 byte +138, a1)`, the flag word +228, and slot 38
    /// (`set_rigidity`). Slot 210 (`update_type_classes`, 0x2802a0) returns at once, because `modify_type_classes`
    /// is false.
    ///
    /// Slot 51 of EQUAL_DISTANCE (0x4655e0) runs this function, then `DCM2_dimension_data::initialise(g2 byte +138,
    /// false)` of the internal dimension data (+328). That step is open as the same step of the base data.
    pub(super) fn initialise_d_node(&mut self, d: Id<DNode>) {
        self.initialise_d_node_with(d, None);
    }

    /// [`Self::initialise_d_node`] with the argument a1 of slot 51, if the caller gives it. O(1).
    ///
    /// `DCM2_v_node::initialise(a1, …)` calls `DCM2_dimension_data::initialise(g2 byte +138, a1)` (0x384ae0, from
    /// 0xb85ccf). Its help part ([`Self::initialise_dimension_ends`] with a1 as a2) refreshes a help parameter with
    /// `update_hp_cache` (measured: a2 = 0 in the first `re_evaluate` of the two `b3_` scenarios, from
    /// `DCM2_d_node_list::initialise(a1)` of `initialise_nodes`).
    ///
    /// # Panics
    ///
    /// With no argument, for a d node with a help parameter: the argument of the other callers of slot 51 is open
    /// (task B.3).
    pub(super) fn initialise_d_node_with(&mut self, d: Id<DNode>, a1: Option<bool>) {
        if self.d_nodes[d].app_equal_t.is_some() {
            // Slot 51 of `DCM2_application_equal_t_node` is its own function (0xaf79c0): the base function with
            // `(false, true, false)` first, then the t values and the prune.
            self.initialise_base_d_node(d, Some(false));
            self.initialise_application_equal_t(d);
            return;
        }
        self.initialise_base_d_node(d, a1);
    }

    /// The base `DCM2_d_node::initialise(a1, true, false)` (0x414740) of [`Self::initialise_d_node_with`]. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::initialise_d_node_with`].
    fn initialise_base_d_node(&mut self, d: Id<DNode>, a1: Option<bool>) {
        if let Some(class) = self.d_nodes[d].t_d.as_mut() {
            // Slot 51 of a `DCM2_t_curve_length_d_node` (0xaf1f30) writes null into +328 before the base function. A
            // `DCM2_t_equal_derivative_d_node` has the base slot 51.
            class.tcl_star = None;
        } else if self.d_nodes[d].kind == crate::model::kinds::ConstraintKind::CURVE_LENGTH
            && self.star_of_d(d).is_none()
        {
            // Slot 51 of `DCM2_curve_length_d_node` (0x2f4dc0) makes the solve object (+312) first: a g node of the
            // type NOT_GEOMETRY (`DCM2_curve_length_solve_object`, 0x2f4b20) in the g node list of the partition. A
            // `DCM2_tcl_star_d_node` (the type 25) of a tcl star has the slot 51 of the star d nodes (0x9cca40), which
            // calls the base function.
            self.initialise_curve_length_solve_object(d);
        }
        // The first step of `DCM2_dimension_data::initialise(g2 byte +138, a1)` (0x384ae0, from 0xb85ccf): with the byte
        // and no root lock, the two roots (+100) get 0, and +108 gets 0.
        let root_writes = self.globals.root_writes;
        self.d_nodes[d].data.initialise_roots(root_writes);
        let data = &self.d_nodes[d].data;
        if data.parameters != [None, None] || data.vectors != [None, None] {
            let Some(a1) = a1 else {
                panic!(
                    "DCM2_dimension_data::initialise (0x384ae0) of a help parameter or a help vector in \
                     DCM2_v_node::initialise (0xb85c00) comes with task B.3"
                )
            };
            self.initialise_dimension_ends(super::nodes::VNode::D(d), a1);
        }
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (k1, k2) = (
            self.geometry(self.bonds[h1].g_node).kind,
            self.geometry(self.bonds[h2].g_node).kind,
        );
        // Bit 2 of +296: the two g nodes share an offset tree (`shares_offset_tree`, 0x76a180).
        let offset_offset = self.shares_offset_tree(self.bonds[h1].g_node, self.bonds[h2].g_node);
        let node = &mut self.d_nodes[d];
        node.stored_status = [node.s_status[k]; 2];
        node.s_status[k] = UNRESOLVED;
        node.s_status = [node.s_status[k]; 3];
        if iteration == 1 {
            node.previous_status = [node.status; 2];
        }
        // `DCM2_v_node::initialise` (0xb85c00) clears the bits 0, 1, and 4 of +228.
        node.depends_on_inequality = false;
        node.flags = if offset_offset { 4 } else { 0 };
        let class = |kind: GeometryKind| if kind.0 == 12 { 2 } else { kind.0 };
        match node.kind.0 {
            6 if class(k1) == class(k2) => node.flags |= 0x101,
            2 | 43 => node.flags |= 0x100,
            0 if k1 == GeometryKind::LINE && k2 == GeometryKind::LINE => node.flags |= 0x100,
            _ => {}
        }
        self.activate(d);
        self.set_alignment(d);
    }

    /// `DCM2_g_node::initialise_resolving_bias()` (0x5f5f80) and `DCM2_resolving_bias::initialise()` (0x8fc530): the
    /// working record (+16) gets the cached record (+8).
    ///
    /// The copy occurs if the kinds differ or `|w8 − w16| > E` (`comisd` with `jbe`, thus a NaN does not copy). A
    /// fixed node gets {1, 0.0}. No cached record deletes the working record. Then the PGM step: refer to
    /// [`Self::resolving_bias_from_pgm`].
    pub(super) fn initialise_resolving_bias(&mut self, g: Id<GNode>) {
        let e = self.globals.resolutions.relative;
        let node = &mut self.g_nodes[g];
        match node.bias {
            None => node.active_bias = None,
            Some((kind, weight)) => {
                let copy = node
                    .active_bias
                    .is_none_or(|(k16, w16)| kind != k16 || (weight - w16).abs() > e);
                if copy {
                    node.active_bias = Some((kind, weight));
                }
                if node.fixed == FixedState::FIXED {
                    node.active_bias = Some((1, 0.0));
                }
            }
        }
        self.resolving_bias_from_pgm(g);
    }

    /// The PGM step of `DCM2_resolving_bias::initialise` (0x8fc530) and `update_from_pgm` (0x8fc2f0): with
    /// `should_update_resolving_bias` (0x5f5e30) and a PGM frustum pointer (geometry +48),
    /// `DCM2_frustum_wrapper::pgm_g_transform_bias` (0x55df20) asks slot 63 of the profile manager. The answer 1
    /// (`DCM_TRANSFORM_BIAS_CHANGE`) gives the working record {0, 0.0}, and 2 (`DCM_TRANSFORM_BIAS_DONT_CHANGE`) gives
    /// {2, 0.0}, with a new record if necessary. Each other answer does not change the record. O(1).
    ///
    /// # Panics
    ///
    /// For a PGM frustum pointer with no profile manager: the original reads a null pointer.
    pub(crate) fn resolving_bias_from_pgm(&mut self, g: Id<GNode>) {
        let pointer = self.geometry(g).pgm.pointer;
        if pointer.is_null() || !self.should_update_resolving_bias(g) {
            return;
        }
        let Some(manager) = self.pgm.shared_manager() else {
            crate::pgm::not_ported(
                "the transform bias of a PGM frustum pointer with no profile manager",
                0x55_df20,
            );
        };
        self.app.send_frustum_reads();
        match manager.pgm_g_transform_bias(pointer) {
            1 => self.g_nodes[g].active_bias = Some((0, 0.0)),
            2 => self.g_nodes[g].active_bias = Some((2, 0.0)),
            _ => {}
        }
    }

    /// `DCM2_g_node::resolving_bias(null)` (0x5f60d0): the kind of the working record, or 1 with no record. The "no
    /// cache" switch (manager globals byte +146) is 0, thus no frustum call occurs.
    #[must_use]
    pub fn resolving_bias_kind(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].active_bias.map_or(1, |(kind, _)| kind)
    }

    /// `DCM2_g_node_list::initialise_for_resolve(a1)` (0x727f20) on one list, from the head. O(n).
    ///
    /// Slot 239 (0x591740) of each geometry calls `DCM2_geometry::initialise_for_resolve` (0x5b1bb0): the five
    /// transform slots become the identity. The port takes the g2 globals byte +23 as 0. With that byte set, slot 3
    /// keeps its value. Then, with `a1` false, slot 36 (`apply_pgm_pre_transform`, 0x845610) needs g2 byte +24 and a
    /// PGM pre-transform at geometry +352: a no-op in the slice. The geometry of a uni- or a bi-scalable set (the types
    /// 8 and 9) gets the directed identity of its scale direction in each slot (`aniso_set_direction`). After
    /// a set, the function runs on its member list (slot 26).
    ///
    /// A variable g node (a public variable or the variable of a chain) has its own slot 239. The slot 239 of an equal
    /// size (0x47f840) sets the five transforms of its scalar freedom to 0
    /// ([`crate::model::scalar_freedom::initialise_for_resolve`]).
    pub fn initialise_for_resolve(&mut self, list: Id<crate::model::list::NodeList<GNode>>, a1: bool) {
        let _ = a1;
        for g in self.g_list_tree(list) {
            if self.is_variable_g(g) {
                self.variable_g_initialise_for_resolve(g);
                continue;
            }
            if let Some(size) = self.g_nodes[g].equal_size.as_deref_mut() {
                // Slot 239 of an equal size (`DCM2_equal_scalar::initialise_for_resolve`, 0x47f840): slot 24 of its
                // scalar freedom (0x599450).
                crate::model::scalar_freedom::initialise_for_resolve(&mut size.transforms);
                continue;
            }
            if let Some(t) = self.g_nodes[g].t_node.as_deref_mut() {
                // Slot 239 of a t node (`DCM2_t_node::initialise_for_resolve`, 0xafdc80): slot 24 of its scalar
                // freedom (0x599450).
                crate::model::scalar_freedom::initialise_for_resolve(&mut t.transforms);
                continue;
            }
            let geometry = self.geometry_mut(g);
            if geometry.is_not_geometry() {
                continue;
            }
            if matches!(geometry.kind.0, 8 | 9) {
                // `DCM2_geometry::initialise_for_resolve` (0x5b1bb0): each slot reads slot 77 (type 8) or 78 (type 9)
                // with (false, true), then `set_directed_identity`.
                for k in 0..5 {
                    let e = self.aniso_set_direction(g, true);
                    self.geometry_mut(g).slots.slots[k].set_directed_identity(e);
                }
                continue;
            }
            geometry.slots.slots = [Transform2d::IDENTITY; 5];
        }
    }

    /// `DCM2_r_node_list::initialise(false)` (0x72e8c0) on the radius list (+160), with `DCM2_r_node::initialise`
    /// (0x943780) and `DCM2_v_node::initialise` (0xb85c00) for each r node (task G.7). O(n).
    ///
    /// The sequence of the calls comes from [`super::locks::r_node_initialise_sequence`]: the r nodes that are not
    /// locks from the head, then the locks in the opposite sequence of the list. The status 1 goes into the slot of
    /// the state and then into each slot. With manager +2224 = 1, the two previous statuses get the current status.
    /// The fields that the port does not keep: +84, +88, +228, +136, +248, and the activity (slot 52).
    fn initialise_r_nodes(&mut self, p: Id<Partition>) {
        let Some(radii) = self.partitions[p].radii else {
            return;
        };
        let nodes: Vec<_> = nodes_of(&self.r_nodes, &self.r_lists, radii)
            .into_iter()
            .map(|r| (r, self.r_nodes[r].lock.map(|_| self.r_nodes[r].kind)))
            .collect();
        for r in super::locks::r_node_initialise_sequence(&nodes) {
            if self.r_nodes[r].lock.is_some() {
                // Slot 51 of a lock r node (0x943c40) makes the internal nodes of the lock.
                self.initialise_lock_r_node(r);
            } else {
                self.initialise_r_node(r);
                self.activate_r_node(r);
            }
        }
    }

    /// `DCM2_r_node::activate(true)` (slot 52, 0x943b30), which `DCM2_r_node::initialise` (0x943780) calls after the
    /// status steps. O(1).
    ///
    /// 1. `DCM2_v_node::activate(true)` (0xb85610): the bit 0x40 of +228 has no state in the port. The cf node of
    ///    the variable (+128, `DCM_add_vr`) becomes active ([`Self::activate_r_variable_cf`]).
    /// 2. `DCM2_ap_node::activate` (0x61dab0) of the radius bond (+120): [`Self::activate_radius_bond`]. Thus a radius
    ///    bond that `passify_unusable_radii` made passive in the last evaluation is active again. Measured with `gdb`
    ///    in the CAD seed 1223: the second `DCM_evaluate` gives the r node of a fixed circle the status 4 again
    ///    (`set_unusable_status` in `passify_unusable_radii`).
    /// 3. `count_dimension` (0x5a62e0) of the type on the global data of the partition (+56).
    pub(crate) fn activate_r_node(&mut self, r: Id<RNode>) {
        self.activate_r_variable_cf(r);
        let bond = self.r_nodes[r].bond;
        self.activate_radius_bond(bond);
        let p = self.partition_of_r(r);
        let kind = self.r_nodes[r].kind.0;
        self.partitions[p].global_data.count_dimension(kind);
    }

    /// The cf node step of `DCM2_v_node::activate(true)` (0xb85610) for the r node `r`: `DCM2_ap_node::activate`
    /// (0x61dab0) of the cf node of its variable (+128), if it has one ([`Self::set_dimension_cf_passive`]). O(1).
    pub(crate) fn activate_r_variable_cf(&mut self, r: Id<RNode>) {
        if let Some(v) = self.r_nodes[r].variable {
            self.set_dimension_cf_passive(v, false);
        }
    }

    /// The status steps of `DCM2_v_node::initialise` (0xb85c00) for one r node: the stored statuses get the status of
    /// the state, the status 1 goes into the slot of the state and then into each slot, and with manager +2224 = 1 the
    /// two previous statuses get the current status. O(1).
    ///
    /// Then `DCM2_r_node::initialise` (0x943780) writes 0 into the dword +248, of which the port keeps the bit 0
    /// ([`RNode::fully_incremental`]). `DCM2_lock_r_node::initialise` (0x943c40) does not write it.
    pub(crate) fn initialise_r_node(&mut self, r: Id<RNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        let node = &mut self.r_nodes[r];
        node.stored_status = [node.s_status[k]; 2];
        node.s_status[k] = UNRESOLVED;
        node.s_status = [node.s_status[k]; 3];
        if iteration == 1 {
            node.previous_status = [node.status; 2];
        }
        // `DCM2_v_node::initialise` (0xb85c00) clears the bits 0, 1, and 4 of +228.
        node.depends_on_inequality = false;
        if node.lock.is_none() {
            node.fully_incremental = false;
        }
    }

    /// `DCM2_idimension_system::initialise_nodes(a1)` (0x640540) for the slice. O(n) in the nodes.
    ///
    /// The calls of the original that do nothing for the slice, with their conditions:
    ///
    /// - `DCM2_high_level_pgm_d_node_list::initialise` (+2392) is [`Self::initialise_high_level_nodes`]. The auto
    ///   r list (+2920) gets the initialise of a plain r node. The second d list, `auto_dimension_list` (+2912), gets
    ///   the same initialise as the dimension list:
    ///   it holds the candidate of the auto-dimension (`DCM2_autodim_applier::add_dimension`). The radius list (+160) gets
    ///   `initialise_r_nodes`. The e node list (+184) gets [`Self::initialise_equations`], and each public variable
    ///   gets `initialise_value` after the base of the g node.
    /// - `consider_t_nodes` (0xaf7ba0) after the initialise of the lists: with option 1038100, no t node, and a model
    ///   that `model_supported_for_foa` accepts, the temporary t nodes for this solve. Refer to `consider_t_nodes` in
    ///   the module `t_nodes`.
    /// - `initialise_before_preprocess` (slot 196, 0x5e81e0) acts only on the p nodes: refer to
    ///   `p_nodes_before_preprocess` (module `p_node_solve`).
    /// - `propagate_resolving_bias_data` (0x727680): only variable nodes (slot 310) propagate. A public variable
    ///   has no bias in the port (not read).
    /// - `determine_resolution` (slot 265): the slot of `DCM2_g_node` is empty (0x5e8270). Slot 197 of
    ///   `DCM2_g_node` is also empty, but a pattern node has its own slot 197: refer to
    ///   `initialise_after_constraints`, which runs after `count_resolving_bias_data`.
    /// - `impose_pre_snap_position`: the manager globals byte +28 is 0.
    ///
    /// The new level-1 heap (+224) and the empty hash table of its objects (+2832): decompiled lines 44 to 70. The
    /// port has no undesirable heap (+232) and no hash table +2848 (task K.5).
    ///
    /// The objects that the port does not keep: the types tables, the direction alignment table, the internal
    /// freedom list, the bytes +2534 and +2661, the dword +2824, and the manager globals byte +27.
    pub fn initialise_nodes(&mut self, p: Id<Partition>, a1: bool) {
        self.partitions[p].global_data.zero();
        self.partitions[p].conflicting_par_nos.clear();
        self.partitions[p].subdiagram_made.set(false);
        let unknown = self.partitions[p].unknown;
        self.initialise_for_resolve(unknown, false);
        let partition = &mut self.partitions[p];
        partition.unambiguous_watermark = false;
        partition.eqd_resolution_issues = false;
        // The byte +2534 (decompiled line 94, after the heaps): no reader comes between, thus the port writes it here.
        partition.dependence_unresolvable.set(false);
        // `DCM2_g_node_list::initialise` (0x7258c0) also initialises the members of each set after the set.
        let nodes = self.g_list_tree(unknown);
        for &g in &nodes {
            self.initialise_g_node(p, g);
            if self.is_public_variable(g) {
                self.initialise_public_variable(g);
            }
        }
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            self.initialise_d_node_with(d, Some(a1));
        }
        // `DCM2_d_node_list::initialise(a1)` of the auto-dimension list (+2912): the candidate of the auto-dimension.
        let auto = self.partitions[p].auto_dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, auto) {
            self.initialise_d_node_with(d, Some(a1));
        }
        self.initialise_r_nodes(p);
        // `DCM2_r_node_list::initialise(false)` of the auto-dimension r list (+2920): the candidate radius of the
        // auto-dimension, a plain r node.
        if let Some(list) = self.partitions[p].auto_radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
                self.initialise_r_node(r);
                self.activate_r_node(r);
            }
        }
        self.initialise_equations(p);
        self.initialise_high_level_nodes(p);
        self.consider_t_nodes(p);
        self.p_nodes_before_preprocess(p);
        // The walks that follow read the list +56 again: the internal line of a lock (`lock_direction`, 0x942240) is
        // at its head.
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        for &g in &nodes {
            self.initialise_resolving_bias(g);
        }
        let partition = &mut self.partitions[p];
        if !matches!(partition.last_command, 8 | 9) || !partition.bias_propagated {
            partition.bias_propagated = true;
        }
        // `count_resolving_bias_data` (0x7276e0).
        let biased = nodes.iter().filter(|&&g| self.resolving_bias_kind(g) != 1).count();
        let data = &mut self.partitions[p].global_data;
        data.biased = data
            .biased
            .wrapping_add(i32::try_from(biased).expect("a partition holds less than 2^31 nodes"));
        self.initialise_after_constraints(p);
        self.mark_inequality_dependents(p);
        let plan = &mut self.partitions[p].plan;
        plan.level_1_heap = crate::model::heap::Heap::new();
        plan.level_1_items = crate::model::arena::Arena::new();
        plan.level_1_table.clear();
        plan.undesirable_heap = crate::model::heap::Heap::new();
        plan.undesirable_items = crate::model::arena::Arena::new();
        plan.undesirable_table.clear();
        self.partitions[p].plan_counter = 1;
        self.initialise_accuracies(p);
        self.partitions[p].global_data.types_table = 0;
    }

    /// `DCM2_idimension_system::clean_up_nodes()` (0x640850, notes section 110.7) for the slice: the lists of a
    /// solved partition go back into the unknown list. O(n).
    ///
    /// 1. The index of the active types table (global data +216) becomes 0. The types tables get `clean_up`
    ///    ([`Self::clean_up_type_classes`]). The depth manager, the constraint loops, and the internal freedom table
    ///    have no state in the port.
    /// 2. The erase of the list at +2648, of the system dimension list (+144), of the system radius list (+152), of
    ///    the system equation list (+200), and of the soft references (+216). The port has only the system
    ///    dimension list: slot 21 on its head until it is empty ([`Self::erase_system_dimensions`]). It holds the
    ///    between-fixed d nodes of `prune_overconstrained`. Before the erase, the nodes of the pre-resolve lists (+120,
    ///    +128) go back to +104 and +144 ([`Self::move_pre_res_lists_back`]).
    /// 3. `DCM2_d_node_list::clean_up` on the dimension list, from the head: slot 37 of a d node
    ///    (`DCM2_d_node::clean_up`, 0x414c90) moves a bond back to its initial g node ([`Self::clean_up_d_node`]).
    ///    The bonds on a radius child of `split_radius` or on a one-point child of `split_off_one_point` go back to
    ///    the parent. The other d lists are empty. The r nodes have no state for `DCM2_r_node_list::clean_up`.
    /// 4. The unresolved list (+80), the resolved list (+72), and the unresolvable list (+88) move into the unknown
    ///    list, each node to the head. Thus the unknown list becomes reverse(unresolvable) ++ reverse(resolved) ++
    ///    reverse(unresolved) ++ the old unknown list.
    /// 5. The temporary lists "gtemp" and "gtemp2" keep this order. A set g node gets slot 37 in the loop "gtemp2",
    ///    thus the sets get it first, from the head of the list ([`Self::clean_up_set`]). The nodes go back into the
    ///    unknown list from its tail, and each node that is not a set gets slot 37 (`DCM2_g_node::clean_up`,
    ///    0x5fb440) after its move ([`Self::clean_up_listed_g_node`]). Slot 255, slot 315
    ///    (`null_system_pointers`) and `restore_cf_list` have no effect on a plain g node, and `restore_offset_tree`
    ///    gives the offsets of a split child back to its parent ([`Self::restore_offset_tree`]).
    ///    Slot 37 deletes the rigid transforms of the geometry (slot 25, 0x5b0ae0). Then, if `system(true)` (slot 55)
    ///    is true, it erases the node (slot 21): a split child ([`Self::erase_split_child`]), a child of
    ///    `make_split_child` or a marker ([`Self::clean_up_split_node`], before the test of `system`), a chain g node and its
    ///    variable g node ([`Self::erase_chain_node`]), a resolved set ([`Self::erase_resolved_set`]), a numeric
    ///    g node or a partly over-defined node ([`Self::erase_numerical_g_node`]), or the drag partner of a line (`erase_drag_partner`, an internal
    ///    geometry with no application pointer). Else `remove_chains` (0x2d98a0) empties the chain array (+248),
    ///    and the computing object (+304) becomes null. The other objects of that function have no state in the port.
    /// 6. `set_undo_for_dynamic(true)` on the unknown list and on the dimension list
    ///    ([`Self::set_lists_undo_for_dynamic`]). The two heaps with their hash tables, the artificially fixed object,
    ///    the g2 object at +72, and the dword +2528 have no state in the port. The resolve stage makes its own heaps.
    ///    `initialise_step_handlers(false)` (decompiled line 209) removes the two step handlers, and the byte +2537
    ///    becomes 0: the port does these two steps before step 3.
    ///
    /// Thus the removal of a split child occurs in the order of the original: the CONCENTRIC of the split goes in
    /// step 2, the moved bonds go back in step 3, and the child goes in step 5 with an empty bond list.
    ///
    /// # Panics
    ///
    /// If an internal g node that is not a split child is in a list: `DCM2_g_node::erase` of an application node
    /// sends `erasing` to the partition (task G.7).
    pub(crate) fn clean_up_nodes(&mut self, p: Id<Partition>) {
        self.partitions[p].global_data.types_table = 0;
        self.clean_up_type_classes(p);
        // Slot 21 of each depth root seed of the list +2640 (the decompiled lines 49 and 50).
        self.partitions[p].depth_seeds.clear();
        self.move_pre_res_lists_back(p);
        self.erase_system_dimensions(p);
        self.erase_system_radii(p);
        self.erase_system_equations(p);
        // Slot 21 (`DCM2_soft_reference::erase`, 0x980970) of each node of the soft reference list (+216).
        self.partitions[p].soft_references.clear();
        // `initialise_step_handlers(false)` (the decompiled line 209): the two step handlers go.
        self.initialise_step_handlers(p, false);
        // The byte +2537 of `apply_move_transforms` (the decompiled line 210).
        self.partitions[p].move_transforms_applied = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            self.clean_up_d_node(d);
        }
        // `DCM2_d_node_list::clean_up` of the auto-dimension list (+2912), after the list +112 (empty in the port).
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].auto_dimensions) {
            self.clean_up_d_node(d);
        }
        self.clean_up_lock_r_nodes(p);
        // The loop list clean-up also empties the loops of the directed distances.
        self.partitions[p].plan.directed_loops.clear();
        let partition = &self.partitions[p];
        let (unknown, resolved, unresolved) = (partition.unknown, partition.resolved, partition.unresolved);
        let sources = [Some(unresolved), Some(resolved), partition.plan.unresolvable];
        for source in sources.into_iter().flatten() {
            move_all(
                &mut self.g_nodes,
                &mut self.g_lists,
                source,
                Some(unknown),
                |nodes, lists, node, target| move_to_list(nodes, lists, node, target, None),
            );
        }
        self.clean_up_g_lists(unknown);
        self.set_lists_undo_for_dynamic(p);
    }

    /// The three loops of the g nodes at the end of `clean_up_nodes` (0x640850, the decompiled lines 97 thru 145),
    /// with the two temporary lists "gtemp" and "gtemp2". O(n) in the nodes, plus their clean up.
    ///
    /// 1. "gtemp": while the unknown list is not empty, its head gets slot 255 (for a set g node
    ///    `restore_set_members`, 0x95d290, else the empty 0x5e8270), and then goes to the head of "gtemp". Thus
    ///    "gtemp" has the reverse sequence of the unknown list.
    /// 2. "gtemp2": while "gtemp" is not empty, its tail goes to the head of "gtemp2", and a set g node (the geometry
    ///    type bits 0x4000380) gets slot 37 ([`Self::clean_up_set`]). The clean up of a set puts each member, from
    ///    the head of the member list, at the head of "gtemp2".
    /// 3. While "gtemp2" is not empty, its head goes to the head of the unknown list, and a node that is not a set g
    ///    node gets slot 37 ([`Self::clean_up_listed_g_node`]).
    ///
    /// Thus the unknown list keeps its sequence, and the members of an erased set take the position of the set, in
    /// the sequence of the member list. `gdb` measured the wide model of the seed 4984: an internal set at the head of
    /// the unknown list gives its members first, and the line 11 after them.
    pub(super) fn clean_up_g_lists(&mut self, unknown: Id<NodeList<GNode>>) {
        let gtemp = self.g_lists.insert(NodeList::new());
        while let Some(g) = self.g_lists[unknown].head() {
            if self.is_app_set(g) {
                self.restore_members_of_set(g);
            }
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(gtemp), None);
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, gtemp) {
            self.restore_offset_tree(g);
        }
        let gtemp2 = self.g_lists.insert(NodeList::new());
        while let Some(head) = self.g_lists[gtemp].head() {
            let tail = self.g_nodes[head].links.prev().unwrap_or(head);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, tail, Some(gtemp2), None);
            if self.is_app_set(tail) {
                self.clean_up_set(tail);
            }
        }
        while let Some(g) = self.g_lists[gtemp2].head() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
            if !self.is_app_set(g) {
                self.clean_up_listed_g_node(g);
            }
        }
        self.g_lists.remove(gtemp);
        self.g_lists.remove(gtemp2);
    }

    /// `restore_offset_tree(g)` (0x62f880) of a node of "gtemp" in `clean_up_nodes` (0x640850, decompiled line 121),
    /// after slot 315 and `restore_cf_list`. O(n·k) in the nodes of the offset tree.
    ///
    /// A set g node (slot 26, `glist`) gives each member of its list from the head the same function. A node with
    /// offsets (`n_offsets`) that is not an offset node (slot 12 of the node data), and that is not its own slot 62
    /// (the parent of a split child), gives its offset tree back to that parent: each offset node of
    /// `gather_offset_tree(g, stack, true, false)` from the top that is not a system node (slot 55 with `false`) gets
    /// `reconnect_offset(parent)` ([`Self::reconnect_offset_tree_to`]). Only `split_off_one_point` gives a split child
    /// offsets, and the offset nodes are nodes of the application.
    fn restore_offset_tree(&mut self, g: Id<GNode>) {
        if self.is_app_set(g) {
            for m in self.set_members(g) {
                self.restore_offset_tree(m);
            }
            return;
        }
        if self.g_nodes[g].offsets.is_empty() || self.g_nodes[g].offset_parent.is_some() {
            return;
        }
        if let Some(parent) = self.split_parent(g) {
            self.reconnect_offset_tree_to(g, parent);
        }
    }

    /// Slot 37 of a node of the unknown list in step 5 of [`Self::clean_up_nodes`]. O(b) in the bonds of the node.
    ///
    /// # Panics
    ///
    /// For the erase of an internal application g node (task G.7).
    pub(crate) fn clean_up_listed_g_node(&mut self, g: Id<GNode>) {
        if let Some(t) = self.g_nodes[g].t_node.as_deref() {
            // Slot 37 of an llt node (0xafda90) is empty: the node stays. Slot 37 of a `DCM2_t_node` (0xb026b0) clears
            // its star and runs the base function, whose `system(true)` erases the node (slot 21, 0xb02470).
            if t.kind != super::t_nodes::TNodeKind::LongLived {
                self.clean_up_t_node(g);
            }
            return;
        }
        // Slot 55 of a resolved set (0x911320) gives 1, thus slot 37 erases it (0x912d50).
        if self.g_nodes[g].set.is_some() {
            self.erase_resolved_set(g);
            return;
        }
        // Slot 55 of a scalable g node (0x35c7b0, `DCM2_part_od_sub_g_node::system`) gives 1, thus slot 37 erases
        // it with the base `DCM2_g_node::erase` (0x5fb5b0).
        if self.g_nodes[g].scalable.is_some() {
            self.erase_scalable_node(g);
            return;
        }
        // Slot 55 of an affine g node is the same function (0x35c7b0).
        if self.g_nodes[g].affine.is_some() {
            self.erase_affine_node(g);
            return;
        }
        let node = &self.g_nodes[g];
        if !self.geometries[node.geometry].is_not_geometry() {
            let slots = &mut self.geometries[node.geometry].slots;
            slots.rigid = None;
            slots.rigid_copy = None;
        }
        // A child of `make_split_child` and a marker give 1 from their own `system` (0x5e4610 reads the split
        // data, and 0x9b0710 gives 1). The copy geometry of a child can read the geometry of its parent, which an
        // erase before it can free (measured with `gdb` in `x2_comsol_polygon`: the internal line cn 22 with no
        // application pointer is erased before its children, and the port erases it as a drag partner), thus the
        // test of a split node comes first.
        if self.clean_up_split_node(g) {
            return;
        }
        // Slot 55 of a radius, position, or angular child (0x35c7b0) gives 1 and reads no geometry. The copy
        // geometry of a radius child of a split child reads the geometry of that split child, which
        // `clean_up_split_node` can erase first (the CAD model of the seed 35659, size 30).
        if self.g_nodes[g].original.is_some() {
            self.erase_split_child(g);
            return;
        }
        // `system(true)` (0x5e4610): bit 0 of +492 selects bit 1 of +492, else slot 6 of the geometry.
        let flags = self.g_nodes[g].flags_492;
        // Slot 55 of a split child (`DCM2_radius_g_node::system`, 0x35c7b0, refer to `system_node`) gives 1 with no
        // read of its copy geometry. The original of that copy is the geometry of the parent, which an erase before
        // the child can free (an internal line with no application pointer, erased as a drag partner).
        let system = self.g_nodes[g].original.is_some()
            || if flags & 1 != 0 {
                flags & 2 != 0
            } else {
                self.geometry_internal(g)
            };
        let node = &self.g_nodes[g];
        if node.chain.is_some() || node.variable.is_some() {
            self.erase_chain_node(g);
        } else if node.subdiagram.is_some() || node.part_od.is_some() {
            self.erase_numerical_g_node(g);
        } else if node.star.is_some() {
            self.erase_star_g_node(g);
        } else if node.pgm_hub.is_some() {
            // Slot 55 of a hub is the base function, and its geometry is internal: slot 37 erases it (slot 21,
            // 0x83a160).
            self.erase_hub_g_node(g);
        } else if node.symmetric_pair.is_some() {
            // Slot 55 of a symmetric pair (0xae24c0) gives 1, thus slot 37 erases it (0xae2560).
            self.erase_symmetric_pair(g);
        } else if node.equally_local_pair.is_some() {
            // Slot 55 of an equally local pair is the base function, and its geometry is internal: slot 37 erases
            // it (slot 21, 0x47e800).
            self.erase_equally_local_pair(g);
        } else if node.ladder_set.is_some() {
            // Slot 55 of a ladder resolved set (0xae4d80) gives 1, thus slot 37 erases it (0xae7100).
            self.erase_ladder_set(g);
        } else if system && self.geometry(g).app.is_null() && self.g_nodes[g].pattern.is_some() {
            // The internal linear pattern node of a directed distance with a dd alignment
            // (`add_pattern_constraints`, 0x3bdbb0).
            self.erase_internal_pattern_node(g);
        } else if system && self.geometry(g).app.is_null() {
            // The other internal nodes of the port with no application pointer: a drag partner, and the rho
            // variable and the internal control points of a conic (`process_conic`, 0x3103f0). Their d nodes are
            // in the system dimension list, which step 2 erased. The bit 21 of +488 is not a test, because
            // `set_partner(null)` and `initialise` clear it.
            self.erase_drag_partner(g);
        } else if system && self.g_nodes[g].public_variable.is_some() {
            // The variable of the terms of a p node (`initialise_before_preprocess`, 0x858500): its geometry has the
            // application pointer of the p node at +40, and it is internal (+32 is 0). Step 2 erased its
            // `DCM2_var_para_d_node`, whose `erase_from_v_node_erase` (0xb7fa60) took path 2. Thus
            // `DCM2_variable_g_node::erase` (0xb7f840) finds no cf node at +528 and no ic node, and
            // `DCM2_g_node::erase` (0x5fb5b0) of a system node sends no `erasing` notice and no `erased_node`.
            assert!(
                self.public_variable(g).dimension.is_none() && self.bond_lists[self.g_nodes[g].bonds].is_empty(),
                "the erase of an internal variable with its d node or with a bond in clean_up (0xb7f840) comes with \
                 task B.2"
            );
            self.remove_variable_g_node(g);
        } else {
            assert!(
                !system,
                "the erase of an internal application g node in clean_up (0x5fb5b0) comes with task G.7"
            );
            // `remove_chains` (0x2d98a0) frees the chain array (+248), then 0x5fb440 writes null into the
            // computing object (+304) of a node that it does not erase.
            // Slot 315 (`null_system_pointers`) of a spline: `DCM2_spline_g_node_data::null_system_pointers`. Then
            // 0x5fb440 calls slot 43 of the node data (`DCM2_spline_g_node_data::clean_up`).
            if self.geometry(g).kind == crate::model::kinds::GeometryKind::SPLINE {
                self.spline_null_system_pointers(g);
                self.spline_clean_up(g);
            }
            // The same two slots of a conic: `DCM2_conic_g_node_data::null_system_pointers` (0x308ea0) and
            // `clean_up` (0x307c60).
            if self.geometry(g).kind == crate::model::kinds::GeometryKind::CONIC {
                self.conic_null_system_pointers(g);
                self.conic_mut(g).rho_variable = None;
            }
            // Slot 37 of a size: `DCM2_equal_size::clean_up` (0x489c60), then the base function.
            if self.is_external_equal_dist(g) {
                self.clean_up_external_equal_dist(g);
            }
            let node = &mut self.g_nodes[g];
            // `DCM2_relative_transform_node::clean_up` (slot 37, 0x94b970): the transient count (+552) becomes 0
            // before the base function.
            if let Some(data) = node.relative_transform.as_deref_mut() {
                data.transient_count = 0;
            }
            node.chains.clear();
            node.computing_object = None;
            // 0x5fb440 deletes the drag data (+328) and writes null into it. Thus the next `partition()` does not see
            // a node of the last drag as dragged (`being_dragged_directly` in `add_identicals`). Measured with a `gdb`
            // watchpoint in the `matrix` session of the seed 575: the `DCM_erase_g` after two `DCM_dynamic_evaluateg`
            // deletes the drag data (the status 6) of the dragged point 11 in this function, and the `partition()` of
            // the next `re_evaluate` puts the point into "g_fixed".
            node.drag = None;
            self.clean_up_p_nodes_of_g(g);
        }
    }

    /// `DCM2_pattern_node::erase()` (slot 21, 0x79db80) of the internal linear pattern node of a directed distance,
    /// which slot 37 (`DCM2_g_node::clean_up`, 0x5fb440) calls in step 5 of [`Self::clean_up_nodes`]. O(1).
    ///
    /// Slot 55 (`system(true)`) of the node gives 1, thus the function goes to the base `DCM2_g_node::erase`
    /// (0x5fb5b0) at once, with no call to slot 155 of the reference. The geometry is internal, thus no `erasing`
    /// notice goes to the partition and no callback occurs. Step 2 of `clean_up_nodes` erased the PARALLEL to F, the
    /// PATTERNED d node, and its star d nodes (the system dimension list), and the directed r node (the system radius
    /// list). The node leaves its list, and the node, its bond list, its radius bond list, and its geometry go.
    ///
    /// # Panics
    ///
    /// If the node has a bond or a radius bond: the erase of the remaining d and r nodes of the base erase comes with
    /// task B.4 (part t).
    fn erase_internal_pattern_node(&mut self, g: Id<GNode>) {
        let list = self.g_nodes[g].bonds;
        let radius = self.g_nodes[g].radius_bonds;
        let radius_empty = radius.is_none_or(|l| self.radius_bond_lists[l].is_empty());
        assert!(
            self.bond_lists[list].is_empty() && radius_empty,
            "the erase of an internal pattern node with a bond or a radius bond (DCM2_g_node::erase, 0x5fb5b0) comes \
             with task B.4 (part t)"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, None, None);
        let node = self.g_nodes.remove(g).expect("the pattern node is in the arena");
        self.bond_lists.remove(list);
        if let Some(l) = radius {
            self.radius_bond_lists.remove(l);
        }
        self.geometries.remove(node.geometry);
    }

    /// `DCM2_idimension_system::reset(P, b)`: the clone 0x640e30 of [`Self::reset_with`] with a1 = false, a2 =
    /// false, a3 = b, and a4 = false (notes sections 27.6 and 110.7). O(n) in the nodes.
    pub fn reset(&mut self, p: Id<Partition>, b: bool) {
        self.reset_with(p, false, false, b, false);
    }

    /// `DCM2_idimension_system::reset(a1, a2, a3, a4)` (0x641bd0, notes sections 27.6 and 110.7). O(n) in the nodes.
    ///
    /// A locked partition (byte +3275) does not change. Else:
    ///
    /// 1. With `a1` and the manager globals byte +370 = 0 (no PGM compute, [`crate::pgm::Pgm::in_compute`]), the f nodes of the
    ///    list at +208 are erased ([`Self::erase_flips`]).
    /// 2. If `e_status` is not 0 or `a2` is set: `clean_up_nodes`, `e_status` 0, the byte +2428 = 0, and twelve new
    ///    `DCM2_dof_cache` objects.
    /// 3. The tail `reset_tail` with `a3` and `a4`.
    pub fn reset_with(&mut self, p: Id<Partition>, a1: bool, a2: bool, a3: bool, a4: bool) {
        if self.partitions[p].reset_locked {
            return;
        }
        if a1 && !self.pgm.in_compute {
            self.erase_flips(p);
        }
        if self.partitions[p].e_status != 0 || a2 {
            self.clean_up_nodes(p);
            let partition = &mut self.partitions[p];
            partition.e_status = 0;
            partition.balance_valid = false;
            partition.dof_caches = Default::default();
        }
        self.reset_tail(p, a3, a4);
    }

    /// The tail of [`Self::reset_with`] (0x641bd0, from the test of `a3`): the reset of the edit functions. O(n) in
    /// the nodes.
    ///
    /// With `a3`: [`Self::reset_incremental_things`] with `a4`, the last command 0, and `DCM2_state_check::reset`
    /// (0x9cd650), which removes the nodes of the state check but keeps its mode. Then the byte +2428 = 0, the
    /// changed status 4, and the byte +2785 = 0. `unset_all_singular` and the event observers (event 1) have no
    /// state in the port.
    pub(crate) fn reset_tail(&mut self, p: Id<Partition>, a3: bool, a4: bool) {
        if a3 {
            self.reset_incremental_things(p, a4);
            let partition = &mut self.partitions[p];
            partition.last_command = 0;
            if let Some((_, nodes)) = &mut partition.state_check {
                nodes.clear();
            }
        }
        let partition = &mut self.partitions[p];
        partition.balance_valid = false;
        partition.changed_status = 4;
        partition.solved_statuses_set = false;
        // `unset_all_singular` (0x97c300): the status of the degree of singularity (manager +2508) becomes 4
        // (`DCM_DOS_UNKNOWN`), and with the byte +3092 the singular bits (+228 bit 0x10) of the d, r, and e nodes go.
        // Measured with a watchpoint in `api_3998_30`: the reset of `erase_node(d)` writes the 4.
        if partition.singular_set {
            partition.singular_vs.clear();
            partition.singular_set = false;
        }
        self.dos_status = 4;
    }

    /// `DCM2_idimension_system::prepare(command, &last, a3)` (0x6413f0) with no out-parameter: the result of
    /// [`Self::prepare_with_last`] is not `None`. O(n log n), as [`Self::prepare_with_last`].
    pub fn prepare(&mut self, p: Id<Partition>, command: i32, a3: bool) -> bool {
        self.prepare_with_last(p, command, a3).is_some()
    }

    /// `DCM2_idimension_system::prepare(command, &last, a3)` (0x6413f0, notes sections 26.1 step 4 and 118.3). The
    /// result is `None` after a user abort, else the out-parameter `DCM2_last_status` (`true` for 1).
    ///
    /// Before the two paths, the byte +2785 becomes 0, and the user abort test without a reset runs
    /// ([`Self::user_abort`]). An abort gives `None` and no other change. Else the last status starts at 0.
    ///
    /// The incremental path occurs if the last command is 1, 2, or 6, and the command is 2 or 6. It keeps the plan of
    /// the last solve (the decompiled lines 41 thru 106, notes section 118.3):
    ///
    /// 1. If `e_status` is 1 or 3 and the command is 2, the partition becomes undone: the apply-transforms state 1
    ///    first, and at step 4 the g2 globals byte +136 = 1 and `e_status` 2.
    /// 2. [`Self::incremental_statuses`]: `toggle_status` if `e_status` is 2, `inter_eq_current` on the node lists,
    ///    and `re_initialise(command != 2)` on the g lists in the state 0. The result is the last status: `true` if
    ///    `e_status` is 1, or if it is 3 and the command is 2.
    /// 3. In step 2, `splines_and_conics_undo_control_points` after `toggle_status`, and
    ///    `splines_and_conics_inter_eq_current` after `inter_eq_current` if the spline or the conic count of the
    ///    global data (+28, +32) is not 0 (refer to [`Self::incremental_statuses`]). The full path has no spline step.
    ///    `update_inversion_flag_inter_cache`
    ///    (0x6636b0) on the unknown, the resolved, and the unresolved list changes bit 1 of geometry +376 of a
    ///    circle, which the port does not keep.
    /// 4. The write of step 1, then the last command becomes the command, and `e_status` becomes 2 for the command
    ///    2, else 1.
    ///
    /// The full path: `reset(P, false)`, the last command 1, the apply-transforms state 1,
    /// `reset_inversion_flag_cache` (0x663690) on the unknown, the resolved, and the unresolved list, `order_dcm` if
    /// the manager globals byte +244 is set, and `initialise_nodes(a3)`. The last status stays 0. The inversion flag
    /// cache is the bits 0 to 2 of geometry +376 of a circle (the type bits 0x404), which the port does not keep.
    ///
    /// O(n log n) criteria through `order_dcm`, and O(n) for the other steps.
    pub fn prepare_with_last(&mut self, p: Id<Partition>, command: i32, a3: bool) -> Option<bool> {
        self.partitions[p].solved_statuses_set = false;
        if self.user_abort(false) {
            return None;
        }
        let last = self.partitions[p].last_command;
        if matches!(last, 1 | 2 | 6) && (command & !4) == 2 {
            return Some(self.prepare_incremental(p, command));
        }
        self.reset(p, false);
        self.partitions[p].last_command = 1;
        self.globals.apply_state = ApplyState(1);
        if self.globals.order_in_prepare {
            self.order_dcm(p);
        }
        self.initialise_nodes(p, a3);
        Some(false)
    }

    /// The incremental path of `prepare` (0x6413f0, the decompiled lines 41 thru 106): the steps in the description
    /// of [`Self::prepare_with_last`]. The result is the last status. O(n) in the nodes.
    fn prepare_incremental(&mut self, p: Id<Partition>, command: i32) -> bool {
        let e_status = self.partitions[p].e_status;
        let undone = (e_status & !2) == 1 && command == 2;
        if undone {
            self.globals.apply_state = ApplyState(1);
        }
        let last = self.incremental_statuses(p, command);
        if undone {
            self.globals.prepare_undone = true;
        }
        let partition = &mut self.partitions[p];
        partition.last_command = command;
        partition.e_status = if command == 2 { 2 } else { 1 };
        last
    }
}

/// The initialise steps of `DCM2_idimension_system::evaluate` (0x64f570, notes section 26.2) before and after
/// `resolve_geometries`.
impl<F: Application> System<F> {
    /// `DCM2_idimension_system::set_solving_mode(mode)` (0x635b40).
    ///
    /// The mode m goes to +2432. `DCM_evaluate` gives `DCM_STANDARD_SOLVE` (1), and the manager casts the C enum
    /// to `DCM2_solving_mode` with no change. The g2 globals byte +8 becomes `true` for the localised modes 4 and
    /// 5 and with `solving_for_foa` (g2 byte +104, the first-order test); the partition +3280 is null. The modes 4
    /// and 5 set "use best code". The other modes clear it, unless option 1038100 is on. The manager globals byte +20
    /// is 0, thus its byte +21 has no effect. The mode 4 becomes 5 with option 1038100 on.
    pub fn set_solving_mode(&mut self, p: Id<Partition>, mode: i32) {
        self.partitions[p].mode = mode;
        let localised = matches!(mode, 4 | 5);
        self.globals.correct_s_indices_required = localised || self.globals.solving_for_foa;
        let x2d = self.globals.options.flag(X2D_BEHAVIOUR);
        if localised {
            self.globals.use_best_code = true;
        } else if !x2d {
            self.globals.use_best_code = false;
        }
        if mode == 4 && x2d {
            self.partitions[p].mode = 5;
        }
    }

    /// `DCM2_state_check::save_state(mode, n, list)` (0x9cd430) on the state check at +2440: the mode and a copy of
    /// the listed nodes. O(n).
    pub fn save_state(&mut self, p: Id<Partition>, mode: i32, list: &[Id<GNode>]) {
        self.partitions[p].state_check = Some((mode, list.to_vec()));
    }

    /// `DCM2_g_node_list::enable_cacheing()` (0x72c540) on one list. `DCM2_g_node::enable_cacheing` (0x5f5e00) acts
    /// only on a geometry of the type 4 with no type bit of 0xA703800: slot 198 (`param_cache_enable_cache`, 0x76de20)
    /// turns the evaluation cache of the parametric curve on. The nodes of the slice have no member list (slot 26),
    /// thus the recursion of the original has no effect. O(n).
    pub fn enable_cacheing(&self, list: Id<crate::model::list::NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(curve) = self.geometry(g).parametric.as_deref() {
                curve.cache.borrow_mut().set_enabled(true);
            }
        }
    }

    /// `DCM2_g_node_list::disable_cacheing()` (0x72c1e0) on one list: `DCM2_g_node::disable_cacheing` (0x5f5dd0) on
    /// each parametric curve of the type 4, slot 197 (`param_cache_disable_cache`, 0x76de40), which turns the
    /// evaluation cache off and resets it. O(n).
    pub fn disable_cacheing(&self, list: Id<crate::model::list::NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(curve) = self.geometry(g).parametric.as_deref() {
                curve.cache.borrow_mut().set_enabled(false);
            }
        }
    }

    /// `DCM2_idimension_system::disable_parametric_cacheing()` (0x63c5e0): [`Self::disable_cacheing`] on the unknown
    /// list (+56), the resolved list (+72), and the unresolved list (+80) of the partition `p`. O(n).
    pub fn disable_parametric_cacheing(&self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for l in [q.unknown, q.resolved, q.unresolved] {
            self.disable_cacheing(l);
        }
    }

    /// `DCM2_g_node_list::set_array_index(a)` (0x72b7c0): the array index (+312) of each node of a list becomes `a`.
    /// The function also walks the member list (slot 26) of each node with one, after the node
    /// ([`Self::g_list_tree`]). O(n) in the nodes and the members.
    fn set_array_index(&mut self, list: Id<crate::model::list::NodeList<GNode>>, a: i32) {
        for g in self.g_list_tree(list) {
            self.g_nodes[g].array_index = a;
        }
    }

    /// `DCM2_idimension_system::process_soft_references(n, list)` (0x980600). O(n) with no listed node, plus the walks
    /// of the soft references.
    ///
    /// First the abort test with no reset ([`Self::user_abort`]): an abort gives `false`. Then, with no listed node
    /// (COMSOL gives n = 0) or a localised mode: the array index of each node of the resolved, the unresolved, and the
    /// unknown list becomes −1, and the result is `true`. With listed nodes in a different mode:
    /// `process_soft_reference(true)` ([`Self::process_soft_reference`]), the abort test again,
    /// `process_soft_reference(false)`, the array indexes −1, and then the index of each listed node in the list.
    ///
    /// # Panics
    ///
    /// Where [`Self::process_soft_reference`] panics.
    pub fn process_soft_references(&mut self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        if self.user_abort(false) {
            return false;
        }
        let localising = self.solving_mode_localising(p);
        if !(localising || list.is_empty()) {
            // The listed nodes of a move: the two calls of `process_soft_reference` with an abort test between them,
            // and then each listed node gets its index in +312.
            self.process_soft_reference(p, list, true);
            if self.user_abort(false) {
                return false;
            }
            self.process_soft_reference(p, list, false);
        }
        let partition = &self.partitions[p];
        for l in [partition.resolved, partition.unresolved, partition.unknown] {
            self.set_array_index(l, -1);
        }
        if !(localising || list.is_empty()) {
            for (i, &g) in list.iter().enumerate() {
                self.g_nodes[g].array_index = i32::try_from(i).expect("the index of a listed node fits in an int");
            }
        }
        true
    }

    /// `DCM2_idimension_system::process_chirality_changes()` (0x637f90). The result is `true`. O(n).
    ///
    /// First `DCM2_g_node_list::activate_computing_bonds` (0x72b0a0) on the resolved list
    /// ([`Self::activate_computing_bonds`]). Then, for each d node of the dimension list, from the head: bit 19 of
    /// the flag word F (+120) of its dimension data follows bit 17, and bit 20 follows bit 18. Then `process_flips`
    /// (0x81dbc0) executes the f node list (+208), and each f node is erased: the manager globals byte +370 (a PGM
    /// compute) is 0 in the port. Refer to the module `chirality`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::process_flips`].
    pub fn process_chirality_changes(&mut self, p: Id<Partition>) -> bool {
        self.activate_computing_bonds(self.partitions[p].resolved);
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            let f = &mut self.d_nodes[d].data.flags;
            if (*f & 0x2_0000 != 0) != (*f & 0x8_0000 != 0) {
                *f ^= 0x8_0000;
            }
            if (*f & 0x4_0000 != 0) != (*f & 0x10_0000 != 0) {
                *f ^= 0x10_0000;
            }
        }
        self.process_flips(p);
        self.erase_flips(p);
        true
    }

    /// `DCM2_d_node_list::initialise_help_point_transforms()` (0x72e1d0) on the dimension list (+104), then on the
    /// system dimension list (+144), as each caller of the original does: slot 115 (0xb859e0) of each d node calls
    /// `DCM2_dimension_data::initialise_help_point_transforms`. The system dimension list holds the internal d nodes,
    /// for example the support d nodes of a NORMAL (measured with `gdb` in `wide_112_30`: the help parameter of the
    /// TANGENT support on a spline gets `initialise` from `re_evaluate_compute`).
    ///
    /// `DCM2_dimension_data::initialise_help_point_transforms` (0x387250) calls
    /// `DCM2_dim_end::initialise_help_point_transforms` (0x389340) on the two ends: slot 22 of the help object. For a
    /// help parameter, that is `initialise` (0x619c20, [`crate::model::help_parameter::HelpParameter::initialise`]),
    /// and for a help vector `initialise` (0x619fc0, [`crate::model::help_vector::VectorEnd::initialise_help`]). An end
    /// with no help object does nothing. O(n).
    ///
    /// Slot 115 of EQUAL_DISTANCE (0x465740) does the same step on the internal dimension data (+328) after the base
    /// step.
    ///
    /// # Panics
    ///
    /// For a help point bit with no help object (task G.7).
    pub fn initialise_help_point_transforms(&mut self, p: Id<Partition>) {
        let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
        let nodes: Vec<_> = lists
            .into_iter()
            .flat_map(|l| nodes_of(&self.d_nodes, &self.d_lists, l))
            .collect();
        for d in nodes {
            let node = &mut self.d_nodes[d];
            for data in core::iter::once(&mut node.data).chain(node.internal.as_deref_mut()) {
                for i in 0..2 {
                    match (data.parameters[i].as_mut(), data.vectors[i].as_mut()) {
                        (Some(end), _) => end.help.initialise(),
                        (None, Some(end)) => end.initialise_help(),
                        (None, None) => assert!(!data.help_points[i], "the help point transforms come with task G.7"),
                    }
                }
            }
        }
    }

    /// `DCM2_idimension_system::initialise_step_handlers(a1)` (0x635df0): the distance handler (+2760) and the
    /// angle handler (+2768) go. With `a1`, `make_distance_handler` and `make_angle_handler` make new handlers in
    /// the apply-transforms state 0. The result is `true`.
    ///
    /// The port keeps the distance handler (`make_distance_handler`, the module `distance_steps`) and the angle handler
    /// (`angle_step_handler`, `system/satisfied.rs`) in the partition, which `compute_resolved` reads.
    pub fn initialise_step_handlers(&mut self, p: Id<Partition>, a1: bool) -> bool {
        let (distance, angle) = if a1 {
            let state = self.globals.apply_state;
            self.globals.apply_state = ApplyState(0);
            let distance = self.make_distance_handler(p);
            let angle = self.angle_step_handler(p);
            self.globals.apply_state = state;
            (Some(distance), angle)
        } else {
            (None, None)
        };
        self.partitions[p].distance_handler = distance;
        self.partitions[p].angle_handler = angle;
        true
    }

    /// The steps of `evaluate` (0x64f570) before `resolve_geometries`: `set_solving_mode`, the byte +2436 = 1,
    /// `save_state` with the new mode, `enable_cacheing` on the unknown, the resolved, and the unresolved list, and
    /// `prepare(1, &last, false)`. The byte +3272 = 0 has no reader in the port, and the changed flag of the deduce
    /// object (+2712, its +64) becomes 1. The result is the result of `prepare`. O(n log n), as `prepare`.
    pub fn evaluate_prepare(&mut self, p: Id<Partition>, mode: i32, list: &[Id<GNode>]) -> bool {
        self.set_solving_mode(p, mode);
        self.partitions[p].compute_statuses = true;
        self.partitions[p].deduce.changed = true;
        let mode = self.partitions[p].mode;
        self.save_state(p, mode, list);
        let partition = &self.partitions[p];
        for l in [partition.unknown, partition.resolved, partition.unresolved] {
            self.enable_cacheing(l);
        }
        self.prepare(p, 1, false)
    }

    /// The steps of `evaluate` (0x64f570) after `resolve_geometries`: `process_soft_references`,
    /// `process_chirality_changes`, `initialise_for_resolve(false)` on the resolved, the unknown, and the unresolved
    /// list (in this order), `initialise_help_point_transforms` on the dimension list and on the system dimension
    /// list (empty in the port), `initialise_step_handlers(true)`, and the read of option 17703 into the byte
    /// +2786. The result is `false` if a step fails. O(n).
    pub fn evaluate_initialise(&mut self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        if !self.process_soft_references(p, list) || !self.process_chirality_changes(p) {
            return false;
        }
        let partition = &self.partitions[p];
        for l in [partition.resolved, partition.unknown, partition.unresolved] {
            self.initialise_for_resolve(l, false);
        }
        self.initialise_help_point_transforms(p);
        if !self.initialise_step_handlers(p, true) {
            return false;
        }
        self.partitions[p].jiggle_mode = self.globals.options.get(STATUSES_MODE) != 1;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::dimension::flags::ROOT_LOCK;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;

    fn system(shapes: &[(usize, Shape)]) -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for &(a, _) in shapes {
            s.add_g(AppPtr::from_addr(a)).expect("a geometry");
        }
        s.app.take_log();
        s
    }

    /// `clean_up_nodes` (0x640850) calls `initialise_step_handlers(false)`: the two step handlers go, and the byte
    /// +2537 becomes 0.
    #[test]
    fn clean_up_nodes_removes_the_step_handlers() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0]))]);
        let p = s.main;
        assert!(s.initialise_step_handlers(p, true));
        assert!(s.partitions[p].distance_handler.is_some());
        s.partitions[p].move_transforms_applied = true;
        s.clean_up_nodes(p);
        assert!(s.partitions[p].distance_handler.is_none());
        assert!(s.partitions[p].angle_handler.is_none());
        assert!(!s.partitions[p].move_transforms_applied);
    }

    /// The counters of the global data in the sequence of their offsets, with the offset of each.
    fn counters(d: &GlobalData) -> [(i32, i32); 31] {
        [
            (12, d.circles),
            (16, d.ellipses),
            (20, d.parametrics),
            (28, d.splines),
            (32, d.conics),
            (36, d.offsets),
            (40, d.distances),
            (44, d.tangents),
            (48, d.parallels),
            (52, d.symmetric),
            (56, d.equal_radii),
            (60, d.equal_distances),
            (64, d.equal_angles),
            (68, d.equal_parameters),
            (72, d.equal_ts),
            (76, d.equal_derivatives),
            (80, d.patterned),
            (84, d.patterns),
            (92, d.midstar_centres),
            (96, d.normals),
            (100, d.arc_lengths),
            (104, d.scalable_sets),
            (108, d.uni_scalable_sets),
            (112, d.bi_scalable_sets),
            (116, d.sets),
            (120, d.loop_hubs),
            (164, d.relative_transforms),
            (168, d.type_30),
            (188, d.linear_patterns),
            (192, d.circular_patterns),
            (196, d.locks),
        ]
    }

    /// The offsets of the counters that are not 0.
    fn written(d: &GlobalData) -> Vec<(i32, i32)> {
        let mut out: Vec<_> = counters(d).into_iter().filter(|&(_, n)| n != 0).collect();
        if d.distance_sizes != 0 {
            out.push((212, d.distance_sizes));
        }
        if d.curve_lengths != 0 {
            out.push((200, d.curve_lengths));
        }
        out
    }

    #[test]
    fn count_geometry_writes_the_counter_of_the_switch_of_the_original() {
        let table = [
            (2, 12),
            (3, 16),
            (4, 20),
            (5, 28),
            (6, 32),
            (7, 104),
            (8, 108),
            (9, 112),
            (10, 116),
            (11, 212),
            (16, 188),
            (17, 192),
            (18, 36),
            (19, 36),
            (20, 36),
            (21, 36),
            (24, 120),
            (25, 84),
            (26, 164),
        ];
        for kind in -1..=28 {
            let mut d = GlobalData::default();
            d.count_geometry(GeometryKind(kind));
            d.count_geometry(GeometryKind(kind));
            let expected: Vec<_> = table
                .iter()
                .filter(|&&(t, _)| t == kind)
                .map(|&(_, o)| (o, 2))
                .collect();
            assert_eq!(written(&d), expected, "the type {kind}");
            d.zero();
            assert_eq!(d, GlobalData::default());
        }
    }

    #[test]
    fn count_dimension_writes_the_counter_of_the_switch_of_the_original() {
        let table = [
            (0, 40),
            (4, 48),
            (5, 48),
            (7, 44),
            (9, 52),
            (12, 56),
            (13, 60),
            (16, 80),
            (17, 68),
            (18, 96),
            (19, 76),
            (20, 76),
            (21, 76),
            (22, 76),
            (36, 76),
            (25, 200),
            (30, 168),
            (31, 100),
            (32, 196),
            (33, 196),
            (34, 196),
            (48, 92),
            (67, 64),
            (72, 72),
        ];
        for kind in -1..=80 {
            let mut d = GlobalData::default();
            d.count_dimension(kind);
            let expected: Vec<_> = table
                .iter()
                .filter(|&&(t, _)| t == kind)
                .map(|&(_, o)| (o, 1))
                .collect();
            assert_eq!(written(&d), expected, "the type {kind}");
        }
    }

    /// `count_geometry` (0x5a6230) counts each offset curve (the types 18 thru 21) at +36.
    #[test]
    fn each_offset_curve_counts_at_the_offset_counter() {
        let mut d = GlobalData::default();
        for kind in 18..=21 {
            d.count_geometry(GeometryKind(kind));
        }
        assert_eq!(d.offsets, 4);
    }

    #[test]
    fn the_initialise_counts_an_equal_radius() {
        let mut s = system(&[
            (1, Shape::Circle([0.0, 0.0], 1.0)),
            (2, Shape::Circle([3.0, 0.0], 1.0)),
            (3, Shape::Point([0.0, 0.0])),
            (4, Shape::Point([1.0, 0.0])),
        ]);
        let g: Vec<_> = unknown(&s).into_iter().rev().collect();
        s.app.dimensions.insert(10, (dcm_types::enums::DType::EqualRadius, 0.0));
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("an equal radius");
        let main = s.main;
        s.initialise_nodes(main, false);
        let data = s.partitions[main].global_data;
        assert_eq!((data.equal_radii, data.circles, data.equal_distances), (1, 2, 0));
    }

    /// `DCM2_dimension_data::initialise(g2 byte +138, a1)` (0x384ae0) in the initialise of a d node writes 0 into the
    /// two roots, unless the byte g2 +138 is clear or the root lock is set. Measured with `gdb` in `c8_rectangle`: a drag
    /// writes the roots 2 into the DISTANCE 10 (`DCM2_r_p_pl`), and the `initialise_nodes` of the next `re_evaluate`
    /// writes 0.
    #[test]
    fn the_initialise_of_a_d_node_resets_its_roots() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([4.0, 0.0]))]);
        let g = unknown(&s);
        s.app.dimensions.insert(10, (dcm_types::enums::DType::Distance, 4.0));
        let d = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let roots = |s: &mut System<TestApp>, writes: bool, lock: bool| {
            s.globals.root_writes = writes;
            let data = &mut s.d_nodes[d].data;
            data.roots = [2, 2];
            data.flags = if lock {
                data.flags | ROOT_LOCK
            } else {
                data.flags & !ROOT_LOCK
            };
            s.initialise_d_node(d);
            s.d_nodes[d].data.roots
        };
        assert_eq!(roots(&mut s, true, false), [0, 0]);
        assert_eq!(roots(&mut s, false, false), [2, 2]);
        assert_eq!(roots(&mut s, true, true), [2, 2]);
    }

    #[test]
    fn the_box_uses_minsd_and_maxsd() {
        let mut b = Box2::UNSET;
        assert_eq!(b.max_side(), -2.0e6);
        b.add(Vec2::new(f64::NAN, 1.0));
        assert!(b.set && b.xmin.is_nan() && b.xmax.is_nan());
        // The next point replaces the NaN, because minsd and maxsd give the second operand.
        b.add(Vec2::new(5.0, -2.0));
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax), (5.0, 5.0, -2.0, 1.0));
        assert_eq!(b.max_side(), 3.0);
        // max_side gives the second operand for a NaN extent.
        b.xmax = f64::NAN;
        assert_eq!(b.max_side(), 3.0);
        b.unset();
        assert_eq!(b, Box2::UNSET);
    }

    #[test]
    fn a_box_of_100_gives_the_test_vector_of_the_notes() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([100.0, 50.0]))]);
        let main = s.main;
        s.globals.apply_state = ApplyState(1);
        s.initialise_accuracies(main);
        assert_eq!(s.globals.model_box.max_side(), 100.0);
        assert_eq!(s.globals.linear_accuracy.to_bits(), 0x3D73_8800_0000_0000);
        assert_eq!(s.globals.linear_accuracy, 1.110_223_024_625_156_5e-12);
        // L/A is approximately 1000, more than 500: +96 = +88.
        assert_eq!(s.globals.incremental_accuracy, s.globals.linear_accuracy);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_large_box_gives_the_incremental_accuracy_of_l_over_a() {
        let mut s = system(&[
            (1, Shape::Circle([1000.0, 0.0], 10.0)),
            (2, Shape::Line([-5.0, 3.0], [1.0, 0.0])),
        ]);
        let main = s.main;
        s.initialise_accuracies(main);
        let b = s.globals.model_box;
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax), (-5.0, 1010.0, -10.0, 10.0));
        let r = s.globals.resolutions;
        assert_eq!(s.globals.linear_accuracy, (1015.0 * r.relative) * 5.0);
        assert_eq!(s.globals.incremental_accuracy, (r.linear / r.angular) * r.relative);
    }

    #[test]
    fn a_small_box_keeps_the_previous_accuracies() {
        let mut s = system(&[(1, Shape::Point([1.0e-9, 0.0]))]);
        let main = s.main;
        s.globals.linear_accuracy = 3.0;
        s.globals.incremental_accuracy = 4.0;
        s.initialise_accuracies(main);
        assert_eq!((s.globals.linear_accuracy, s.globals.incremental_accuracy), (3.0, 4.0));
        // A NaN side also keeps them: the point (0, NaN) gives a NaN y side, and maxsd gives that NaN.
        let g = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown)[0];
        s.geometry_mut(g).cached = Some(GeometryValue::Point {
            position: Vec2::new(0.0, f64::NAN),
        });
        s.initialise_accuracies(main);
        assert!(s.globals.model_box.max_side().is_nan());
        assert_eq!((s.globals.linear_accuracy, s.globals.incremental_accuracy), (3.0, 4.0));
    }

    #[test]
    fn the_state_1_reads_slot_0_and_an_internal_geometry_adds_nothing() {
        let mut s = system(&[(1, Shape::Point([10.0, 0.0])), (2, Shape::Point([300.0, 0.0]))]);
        let main = s.main;
        let ids = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        s.globals.apply_state = ApplyState(1);
        s.geometry_mut(ids[1]).slots.slots[0].set_translation(Vec2::new(0.0, 20.0));
        s.geometry_mut(ids[0]).internal = true;
        s.initialise_accuracies(main);
        let b = s.globals.model_box;
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax), (0.0, 10.0, 0.0, 20.0));
        // The state 0 reads the cached position.
        s.globals.apply_state = ApplyState(0);
        s.initialise_accuracies(main);
        assert_eq!(s.globals.model_box.ymax, 0.0);
    }

    /// Return the nodes of the unknown list of the main partition, from the head.
    fn unknown(s: &System<TestApp>) -> Vec<Id<GNode>> {
        nodes_of(&s.g_nodes, &s.g_lists, s.partitions[s.main].unknown)
    }

    #[test]
    fn initialise_gives_the_first_statuses_and_counts_the_nodes() {
        let mut s = system(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Circle([1.0, 1.0], 1.0)),
            (3, Shape::Line([0.0, 0.0], [1.0, 0.0])),
        ]);
        let [line, circle, point] = unknown(&s)[..] else {
            panic!("three nodes")
        };
        s.fix(point);
        s.app.take_log();
        s.g_nodes[circle].fixed = FixedState::FROZEN;
        s.g_nodes[line].flags = 0x8_0001 | 0x2000_0000;
        s.g_nodes[line].flags_492 = 0x7;
        s.g_nodes[line].sequence = 5;
        s.g_nodes[line].status = 9;
        s.g_nodes[line].underdefined = 16;
        s.globals.apply_state = ApplyState(1);
        let main = s.main;
        s.initialise_nodes(main, false);
        assert_eq!(
            [point, circle, line].map(|g| (s.g_nodes[g].status, s.g_nodes[g].underdefined)),
            [(1, 0), (2, 0), (0, -1)]
        );
        let l = &s.g_nodes[line];
        assert_eq!((l.flags, l.flags_492, l.sequence, l.depth), (0x8_0000, 0x3, -1, -1));
        assert_eq!((l.s_status, l.t_status), ([UNRESOLVED; 3], [TStatus::Exact; 6]));
        // Manager +2224 is 0: the previous statuses keep their values.
        assert_eq!((l.previous_status, l.previous_underdefined), ([0, 0], [-1, -1]));
        let data = s.partitions[main].global_data;
        assert_eq!((data.fixed, data.frozen, data.circles, data.biased), (1, 1, 1, 0));
        assert_eq!(s.partitions[main].plan_counter, 1);
        assert!(s.app.take_log().is_empty());
        // With manager +2224 = 1, the previous statuses get the current ones.
        s.solve_iteration = 1;
        s.g_nodes[line].status = 11;
        s.initialise_nodes(main, false);
        let l = &s.g_nodes[line];
        assert_eq!((l.previous_status, l.previous_underdefined), ([11, 11], [-1, -1]));
        assert_eq!(s.partitions[main].global_data.fixed, 1);
    }

    #[test]
    fn the_working_bias_copies_the_cached_bias_and_counts_it() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        let [a, b] = unknown(&s)[..] else { panic!("two nodes") };
        let e = s.globals.resolutions.relative;
        s.g_nodes[a].bias = Some((0, 2.0));
        s.g_nodes[b].bias = Some((2, 1.0));
        let main = s.main;
        s.initialise_nodes(main, false);
        assert_eq!(s.g_nodes[a].active_bias, Some((0, 2.0)));
        assert_eq!(s.partitions[main].global_data.biased, 2);
        // A change of E or less keeps the old weight. A larger change copies.
        s.g_nodes[a].bias = Some((0, 2.0 + e));
        s.g_nodes[b].bias = Some((2, 1.0 + 4.0 * e));
        s.initialise_nodes(main, false);
        assert_eq!(s.g_nodes[a].active_bias, Some((0, 2.0)));
        assert_eq!(s.g_nodes[b].active_bias, Some((2, 1.0 + 4.0 * e)));
        // A NaN weight does not copy (jbe). A fixed node gets {1, 0.0}, and no record deletes the working record.
        s.g_nodes[a].bias = Some((0, f64::NAN));
        s.g_nodes[b].fixed = FixedState::FIXED;
        s.initialise_nodes(main, false);
        assert_eq!(s.g_nodes[a].active_bias, Some((0, 2.0)));
        assert_eq!(s.g_nodes[b].active_bias, Some((1, 0.0)));
        assert_eq!(s.partitions[main].global_data.biased, 1);
        s.g_nodes[a].bias = None;
        s.initialise_nodes(main, false);
        assert_eq!(s.g_nodes[a].active_bias, None);
        assert_eq!(s.resolving_bias_kind(a), 1);
    }

    #[test]
    fn initialise_for_resolve_writes_the_identity_into_the_five_slots() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0]))]);
        let g = unknown(&s)[0];
        for t in &mut s.geometry_mut(g).slots.slots {
            t.set_translation(Vec2::new(1.0, 2.0));
        }
        s.geometry_mut(g).slots.rigid = Some(Transform2d::IDENTITY);
        s.geometry_mut(g).slots.rigid_copy = Some(Transform2d::IDENTITY);
        let main = s.main;
        s.initialise_nodes(main, false);
        let slots = s.geometry(g).slots;
        assert_eq!(
            (slots.slots, slots.rigid, slots.rigid_copy),
            ([Transform2d::IDENTITY; 5], None, None)
        );
    }

    #[test]
    fn the_d_node_initialise_writes_the_statuses_and_the_flags() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a line");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        s.d_nodes[d].flags |= 0x6;
        s.d_nodes[d].s_status = [7; 3];
        s.d_nodes[d].status = 11;
        s.solve_iteration = 1;
        let main = s.main;
        s.initialise_nodes(main, false);
        let node = &s.d_nodes[d];
        assert_eq!(
            (node.flags, node.s_status, node.previous_status),
            (0x100, [UNRESOLVED; 3], [11, 11])
        );
    }

    #[test]
    fn prepare_takes_the_full_path_with_no_callback() {
        let mut s = system(&[
            (1, Shape::Point([2.0, 0.0])),
            (2, Shape::Point([0.0, 0.0])),
            (3, Shape::Point([1.0, 0.0])),
        ]);
        let main = s.main;
        assert!(s.prepare(main, 1, false));
        assert!(s.app.take_log().is_empty());
        let p = &s.partitions[main];
        assert_eq!((p.last_command, p.changed_status, p.plan_counter), (1, 4, 1));
        assert_eq!(s.globals.apply_state, ApplyState(1));
        // `order_dcm` puts the larger x first.
        let xs: Vec<f64> = unknown(&s)
            .into_iter()
            .map(|g| match s.geometry(g).cached {
                Some(GeometryValue::Point { position }) => position.x,
                _ => f64::NAN,
            })
            .collect();
        assert_eq!(xs, [2.0, 1.0, 0.0]);
    }

    #[test]
    fn the_reset_of_a_solved_partition_moves_the_lists_back() {
        let mut s = system(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([1.0, 0.0])),
            (3, Shape::Point([2.0, 0.0])),
            (4, Shape::Point([3.0, 0.0])),
            (5, Shape::Point([4.0, 0.0])),
            (6, Shape::Point([5.0, 0.0])),
        ]);
        let main = s.main;
        let ids = unknown(&s);
        let (resolved, unresolved) = (s.partitions[main].resolved, s.partitions[main].unresolved);
        let unresolvable = s.g_lists.insert(crate::model::list::NodeList::new());
        s.partitions[main].plan.unresolvable = Some(unresolvable);
        // resolved = [n0, n1], unresolved = [n2, n3], and unresolvable = [n5] from the head. n4 stays in the
        // unknown list.
        for (g, list) in [
            (ids[1], resolved),
            (ids[0], resolved),
            (ids[3], unresolved),
            (ids[2], unresolved),
            (ids[5], unresolvable),
        ] {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
        }
        s.geometry_mut(ids[0]).slots.rigid = Some(Transform2d::IDENTITY);
        s.partitions[main].e_status = 1;
        s.partitions[main].last_command = 1;
        s.partitions[main].state_check = Some((3, ids.clone()));
        s.reset(main, false);
        // unknown = reverse(unresolvable) ++ reverse(resolved) ++ reverse(unresolved) ++ the old unknown list.
        assert_eq!(unknown(&s), [ids[5], ids[1], ids[0], ids[3], ids[2], ids[4]]);
        // Slot 37 (`DCM2_g_node::clean_up`) deletes the rigid transforms.
        assert_eq!(s.geometry(ids[0]).slots.rigid, None);
        let p = &s.partitions[main];
        assert_eq!((p.e_status, p.last_command, p.changed_status), (0, 1, 4));
        assert_eq!(p.state_check, Some((3, ids.clone())));
        s.reset(main, true);
        // The reset of the state check removes the nodes and keeps the mode.
        assert_eq!(
            (s.partitions[main].last_command, s.partitions[main].state_check.clone()),
            (0, Some((3, Vec::new())))
        );
    }

    #[test]
    fn set_solving_mode_keeps_the_mode_and_sets_the_bytes() {
        let mut s = system(&[]);
        let main = s.main;
        s.set_solving_mode(main, 1);
        assert_eq!(s.partitions[main].mode, 1);
        assert!(!s.globals.use_best_code && !s.globals.correct_s_indices_required);
        s.set_solving_mode(main, 4);
        assert_eq!(s.partitions[main].mode, 4);
        assert!(s.globals.use_best_code && s.globals.correct_s_indices_required);
        // With option 1038100 on, the mode 4 becomes 5, and the mode 1 keeps "use best code".
        s.globals.options.set_key(X2D_BEHAVIOUR, 1, || false);
        s.set_solving_mode(main, 4);
        assert_eq!(s.partitions[main].mode, 5);
        s.set_solving_mode(main, 1);
        assert!(s.globals.use_best_code && !s.globals.correct_s_indices_required);
    }

    #[test]
    fn the_evaluate_steps_save_the_state_and_read_option_17703() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        let main = s.main;
        assert!(s.evaluate_prepare(main, 1, &[]));
        let p = &s.partitions[main];
        assert_eq!(
            (p.mode, p.compute_statuses, p.state_check.clone()),
            (1, true, Some((1, Vec::new())))
        );
        let g = unknown(&s)[0];
        s.g_nodes[g].array_index = 3;
        s.geometry_mut(g).slots.slots[0].set_translation(Vec2::new(1.0, 0.0));
        assert!(s.evaluate_initialise(main, &[]));
        assert_eq!(s.g_nodes[g].array_index, -1);
        assert_eq!(s.geometry(g).slots.slots[0], Transform2d::IDENTITY);
        assert!(!s.partitions[main].jiggle_mode);
        s.globals.options.set_key(STATUSES_MODE, 0, || false);
        assert!(s.evaluate_initialise(main, &[]));
        assert!(s.partitions[main].jiggle_mode);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_state_1_adds_the_offset_1_to_the_radius() {
        let mut s = system(&[(1, Shape::Circle([10.0, 0.0], 1.0))]);
        let main = s.main;
        let g = unknown(&s)[0];
        s.geometry_mut(g).slots.slots[0].offset_1 = 2.0;
        s.globals.apply_state = ApplyState(1);
        s.initialise_accuracies(main);
        let b = s.globals.model_box;
        assert_eq!((b.xmin, b.xmax, b.ymin, b.ymax), (0.0, 13.0, -3.0, 3.0));
    }

    #[test]
    fn a_second_prepare_resets_a_solved_partition_and_orders_it_again() {
        let mut s = system(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([2.0, 0.0])),
            (3, Shape::Point([1.0, 0.0])),
        ]);
        let main = s.main;
        assert!(s.prepare(main, 1, false));
        // A solve that put two nodes into the resolved list and gave them the status 11.
        let resolved = s.partitions[main].resolved;
        for g in unknown(&s).into_iter().take(2) {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(resolved), None);
            s.g_nodes[g].status = 11;
        }
        s.partitions[main].e_status = 1;
        s.solve_iteration = 1;
        assert!(s.prepare(main, 1, false));
        assert!(s.g_lists[resolved].is_empty());
        let nodes = unknown(&s);
        let xs: Vec<f64> = nodes
            .iter()
            .map(|&g| match s.geometry(g).cached {
                Some(GeometryValue::Point { position }) => position.x,
                _ => f64::NAN,
            })
            .collect();
        assert_eq!(xs, [2.0, 1.0, 0.0]);
        let previous: Vec<[i32; 2]> = nodes.iter().map(|&g| s.g_nodes[g].previous_status).collect();
        assert_eq!(previous, [[11, 11], [11, 11], [0, 0]]);
        let p = &s.partitions[main];
        assert_eq!((p.e_status, p.last_command, p.plan_counter), (0, 1, 1));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_incremental_path_keeps_the_lists_and_gives_the_last_status() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))]);
        let main = s.main;
        let [a, b] = unknown(&s)[..] else { panic!("two nodes") };
        assert_eq!(s.prepare_with_last(main, 1, false), Some(false));
        // A solved partition: e_status 1, with the status 11 of the last output in +496.
        s.partitions[main].e_status = 1;
        s.g_nodes[a].status = 11;
        s.globals.apply_state = ApplyState(4);
        assert_eq!(s.prepare_with_last(main, 6, false), Some(true));
        let q = &s.partitions[main];
        assert_eq!((q.last_command, q.e_status, q.plan_counter), (6, 1, 1));
        // `inter_eq_current` copies +496 into +500, and `re_initialise` writes the start values in the state 0.
        let node = &s.g_nodes[a];
        assert_eq!((node.previous_status[0], node.status, node.underdefined), (11, 0, -1));
        assert_eq!(unknown(&s), [a, b]);
        assert_eq!(s.globals.apply_state, ApplyState(4));
        assert!(!s.globals.prepare_undone);
        // The command 2 with e_status 1 makes the partition undone: the state 1 and the g2 byte +136.
        assert_eq!(s.prepare_with_last(main, 2, false), Some(true));
        let q = &s.partitions[main];
        assert_eq!((q.last_command, q.e_status), (2, 2));
        assert!(s.globals.prepare_undone);
        assert_eq!(s.globals.apply_state, ApplyState(1));
        // e_status 3 with the command 6 gives the last status 0.
        s.partitions[main].e_status = 3;
        assert_eq!(s.prepare_with_last(main, 6, false), Some(false));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_chirality_changes_copy_bits_17_and_18() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(9, (dcm_types::enums::DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        let base = s.d_nodes[d].data.flags & !0x1E_0000;
        for (before, after) in [
            (0x2_0000, 0xA_0000),
            (0x8_0000, 0),
            (0x4_0000, 0x14_0000),
            (0x1E_0000, 0x1E_0000),
        ] {
            s.d_nodes[d].data.flags = base | before;
            assert!(s.process_chirality_changes(s.main));
            assert_eq!(s.d_nodes[d].data.flags, base | after, "{before:#x}");
        }
    }

    /// `DCM2_r_node::initialise` (0x943780) activates the radius bond again (slot 52, 0x943b30): the bond that
    /// `passify_unusable_radii` made passive is active again for the next evaluation, and the r node has the status 1.
    #[test]
    fn the_initialise_of_an_r_node_activates_its_radius_bond() {
        let mut app = TestApp::default();
        app.shapes.insert(2, Shape::Circle([0.0, 0.0], 1.0));
        app.dimensions.insert(10, (dcm_types::enums::DType::Radius, 1.5));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        let h = s.r_nodes[r].bond;
        s.passify_radius_bond(h);
        assert_eq!(s.g_nodes[c].radius_bond_counts.0, [0, 1]);
        let p = s.partition_of(c);
        s.initialise_r_nodes(p);
        assert!(!s.radius_bonds[h].passive);
        assert_eq!(s.g_nodes[c].radius_bond_counts.0, [1, 1]);
        let k = super::super::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.r_nodes[r].s_status[k], UNRESOLVED);
    }
}
