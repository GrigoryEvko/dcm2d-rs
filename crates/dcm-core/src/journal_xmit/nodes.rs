//! The node writers of `DCM2_debug_xmit` (unit `dcm_xmit.cpp`): the display list (`xmit_dislis`, 0x33b4d0), the g
//! nodes (`xmit_gnodes`, 0x348be0), the d nodes (`xmit_dnodes`, 0x33dda0), the r nodes (`xmit_rnodes`, 0x33ef30), and
//! the e nodes (`xmit_enodes`, 0x3449d0).
//!
//! The writers read the values of the application geometries in the apply state 0 with the manager globals byte
//! +146 set (the "query" argument of `set_lists`, 0x34a010). Thus each value read of a geometry of the application
//! calls the frustum: `DCM2_point::point_value` (0x5b7620), `DCM2_line::line_base_point` (0x5b76c0),
//! `DCM2_line::line_direction` (0x5b9fc0), `DCM2_circle::circle_centre` (0x5b7750), and `DCM2_circle::circle_radius`
//! (0x5b8b40) call `DCM2_geometry::*` of the base class, which asks the application. The values of the dimensions
//! (`DCM2_dimension_data::value`, 0x384310), the alignments, and the rigidities also ask the application. The writers
//! of the port make the same calls in the same sequence, thus the log and the journal line numbers agree.
//!
//! The port has the point, the line, and the circle, the constraints with no help point and no p node, and the radius
//! dimensions. Each other part stops with a named panic (task B.7, part b).

use d3u::geom::Vec2;
use d3u::journal::{xmit_double_text, xmit_signed_double_text};
use dcm_frustum::app::Application;
use dcm_types::handles::AnyNode;
use dcm_types::texts;

use super::Lines;
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::delete::{d_handle, g_handle, r_handle};
use crate::system::e_node::{ENode, EType};
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, FixedState, GNode, RNode, VNode};
use crate::system::queries::Walked;

/// The type bits of the nodes that are not geometries (0xA703800): the variables and the internal nodes.
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The type bits of the four set types (0x4000380).
const SET_TYPES: u32 = 0x0400_0380;
/// The type bits of the geometries with a position (0xF847F): slot 169 (`value`) gives it.
const WITH_POSITION: u32 = 0x000F_847F;
/// The key of option 10060 (`DCM_OP_VERSION_NUMBER`): the status writers read its typed value.
const VERSION_NUMBER: i32 = 10060;
/// The key of option 10080 (`FRESOLVE_NOT_CONSISTENT_DRAG`).
const NOT_CONSISTENT_DRAG: i32 = 10080;
/// The public status `G_UNDER_DEFINED` (11).
const G_UNDER_DEFINED: i32 = 11;

/// Stop with the named panic of a part of the writer that has no port.
fn not_ported(part: &str) -> ! {
    panic!("DCM2_debug_xmit (dcm_xmit.cpp): {part} has no port (task B.7, part b)")
}

/// The text of a `DCM2_node_status` with the short forms: `DCM2_enum_to_string(DCM2_node_status, true)` (0x5f9a40).
/// `None` for a value with no text.
#[must_use]
pub const fn node_status_text(value: i32) -> Option<&'static str> {
    Some(match value {
        0 => "NON_ALGEBRAIC",
        1 => "UNRESOLVED",
        2 => "NOT_RESOLVABLE",
        3 => "OVER_DEF",
        4 => "BETWEEN_FIXD",
        5 => "BETWEEN_SET_MEMBERS",
        6 => "NOT_CONSISTENT_DIMENSIONS",
        7 => "NOT_CONSISTENT_OTHER",
        8 => "NOT_CONSISTENT_UNKNOWN",
        9 => "NOT_CONSISTENT_PENDING",
        10 => "NOT_CHANGED",
        11 => "RESOLVED",
        12 => "WELL_DEF",
        13 => "UNDER_DEF",
        14 => "PRUNED",
        15 => "REDUNDANT",
        16 => "UNKNOWN",
        _ => return None,
    })
}

/// The text of a `g_node_status` with the short forms: `DCM2_enum_to_string(g_node_status, true)` (0x652100).
#[must_use]
pub const fn g_status_text(value: i32) -> Option<&'static str> {
    match value {
        1 => Some("G_FIXD"),
        2 => Some("G_FRZN"),
        _ => texts::g_node_status(value),
    }
}

/// The text of an enum value, or the stop of the writer: a null text makes the stream of the original fail
/// (`std::ios::clear` with the bad bit), and the port has no such state.
fn text_or_stop(text: Option<&'static str>, what: &str, value: i32) -> &'static str {
    text.unwrap_or_else(|| not_ported(&format!("a {what} {value} with no text (the stream fails)")))
}

/// The key of a tag node: the node that `set_tag` (0x33dac0) gives a tag.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Tagged {
    /// A g node
    G(Id<GNode>),
    /// A d node
    D(Id<DNode>),
    /// An r node
    R(Id<RNode>),
    /// An e node
    E(Id<ENode>),
}

/// The state of `DCM2_debug_xmit` that the node writers use: the output, the counters, and the tag list (+56).
pub(super) struct Writer<'w, 'o, F> {
    /// The system
    pub s: &'w mut System<F>,
    /// The output
    pub lines: &'w mut Lines<'o>,
    /// The position counter (+20). The initial value is 1 (0xB8C830)
    position: i32,
    /// The tag counter (+24). The initial value is 1
    tag: i32,
    /// The picking tag counter (+28). The initial value is 1
    picking: i32,
    /// The tags of `set_tag`: each node has the first tag that it got
    tags: Vec<(Tagged, i32)>,
    /// The row counter of the variables and the equations (+48): the second coordinate of their positions is
    /// 128 − 6 · row. The initial value is 0
    row: i32,
    /// The variables of `set_lists` (+152, the count at +144) in the sequence of their creation numbers: the name of
    /// a variable is `v` and its place from 1
    variables: Vec<Id<GNode>>,
}

impl<'w, 'o, F: Application> Writer<'w, 'o, F> {
    /// Make the writer of `initialise` (0x337830): the counters +20, +24, and +28 start at 1, and the row counter +48
    /// at 0. `variables` is the array of the variables of `set_lists`.
    pub(super) fn new(s: &'w mut System<F>, lines: &'w mut Lines<'o>, variables: Vec<Id<GNode>>) -> Self {
        Self {
            s,
            lines,
            position: 1,
            tag: 1,
            picking: 1,
            tags: Vec::new(),
            row: 0,
            variables,
        }
    }

    /// Take the next row (+48).
    fn next_row(&mut self) -> i32 {
        let row = self.row;
        self.row += 1;
        row
    }

    /// The place from 1 of the variable `v` in the array of the variables (+152), or 0 (the loops of
    /// `write_variable`, 0x342db8, and `get_expression`, 0x342060). O(n) in the variables.
    fn variable_index(&self, v: Id<GNode>) -> i32 {
        self.variables
            .iter()
            .position(|&known| known == v)
            .map_or(0, |index| i32::try_from(index + 1).unwrap_or(i32::MAX))
    }

    /// Take the next tag (+24).
    fn next_tag(&mut self) -> i32 {
        let tag = self.tag;
        self.tag += 1;
        tag
    }

    /// Take the next position (+20).
    fn next_position(&mut self) -> i32 {
        let position = self.position;
        self.position += 1;
        position
    }

    /// Take the next picking tag (+28).
    fn next_picking(&mut self) -> i32 {
        let picking = self.picking;
        self.picking += 1;
        picking
    }

    /// `set_tag(node, tag)` (0x33dac0): a node that has a tag keeps it.
    fn set_tag(&mut self, node: Tagged, tag: i32) {
        if !self.tags.iter().any(|&(known, _)| known == node) {
            self.tags.push((node, tag));
        }
    }

    /// `get_tag(g)` (0x33bd60): the tag of the part parent of `g` (slot 62 gives the node itself for the nodes of the
    /// port, then slot 316), or 0.
    fn g_tag(&self, g: Id<GNode>) -> i32 {
        let parent = self.s.part_parent(g);
        self.tag_of(Tagged::G(parent))
    }

    /// The tag of a node, or 0 (`get_tag_of_node`, 0x33bcf0).
    fn tag_of(&self, node: Tagged) -> i32 {
        (self.tags.iter())
            .find(|&&(known, _)| known == node)
            .map_or(0, |&(_, tag)| tag)
    }

    /// The text label of a node (`D3U_text_label`) with each space as `@`, for `TEXT_LABEL`.
    fn text_label(&self, node: Walked) -> Option<String> {
        let bytes = self.s.labels.get(&node)?;
        Some(String::from_utf8_lossy(bytes).replace(' ', "@"))
    }

    /// The handle of a node (`NODE_HANDLE`, `DCM2_s_node` +52).
    fn handle(&self, node: AnyNode) -> i32 {
        self.s
            .node_handles
            .get(&node)
            .copied()
            .unwrap_or_else(|| not_ported("the handle (DCM2_s_node +52) of a node that the port made with no handle"))
    }

    /// The pointer of a node in the `DCM_LABEL` line.
    fn label(&self, node: AnyNode) -> usize {
        self.s.app.journal_node_pointer(node)
    }

    /// The typed value of option 10060: the status writers write the short form when it is not 0.
    fn status_version(&self) -> i32 {
        self.s.globals.options.get(VERSION_NUMBER)
    }

    /// `xmit_dislis("-1", partition_model, splines_450, false)` (0x33b4d0): the display list with the versions, the
    /// resolutions, and the options of the transmit flag.
    pub(super) fn display_list(&mut self) {
        let s = &*self.s;
        let resolutions = s.globals.resolutions;
        let [a, b, c] = s.behaviour_version();
        let options: Vec<(&'static str, String)> = crate::options::Options::keys(false)
            .into_iter()
            .filter_map(|key| s.globals.options.strings(key))
            .filter(|strings| strings.flag)
            .map(|strings| (strings.name, strings.value))
            .collect();
        let partition_model = i32::from(s.partitioned);
        let splines_450 = i32::from(s.globals.backdoor.splines_450);
        let drag_level = if s.globals.options.get(NOT_CONSISTENT_DRAG) == 2 {
            2
        } else {
            1
        };
        let l = &mut *self.lines;
        l.separator();
        l.entry("CLASS DISPLAY_LIST 0");
        l.entry_text("DCM_VERSION", super::VERSION);
        l.entry_double("RES_LINEAR", resolutions.linear);
        l.entry_double("RES_SIZE", resolutions.linear / resolutions.angular);
        l.entry_text("BEHAVIOUR_VERSION", &format!("{a}.{b}.{c}"));
        for (name, value) in &options {
            l.entry_text(name, value);
        }
        l.entry_int("FPARTITION_MODEL", partition_model);
        l.entry_int("FUPDATE_HELP_POINTS", 0);
        l.entry_int("FSPLINES_450", splines_450);
        l.entry_int("FRESOLVE_NOT_CONSISTENT_DRAG_LEVEL", drag_level);
        l.separator();
    }

    /// `true` if a value read of the geometry of `g` asks the application: the frustum bits (+32 & 7) of a geometry of
    /// the application, with the manager globals byte +146 set.
    fn reads_application(&self, g: Id<GNode>) -> bool {
        !self.s.geometry_internal(g) && self.s.geometry(g).app != dcm_types::AppPtr::NULL
    }

    /// The value of a geometry with no frustum: the cached value in the apply state 0, with no transform.
    fn cached(&self, g: Id<GNode>) -> crate::model::geometry::GeometryValue {
        self.s
            .cached_value(g)
            .unwrap_or_else(|| not_ported("a value read of a geometry with no cache"))
    }

    /// `point_value(true)` (slot 50) of a point.
    fn point(&self, g: Id<GNode>) -> Vec2 {
        if self.reads_application(g) {
            let [x, y] = self.s.app.point_point(self.s.geometry(g).app);
            return Vec2::new(x, y);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Point { position } => position,
            _ => not_ported("the point value of a geometry that is not a point"),
        }
    }

    /// `line_base_point(true)` (slot 51) of a line.
    fn line_point(&self, g: Id<GNode>) -> Vec2 {
        if self.reads_application(g) {
            let [x, y] = self.s.app.line_point(self.s.geometry(g).app);
            return Vec2::new(x, y);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Line { point, .. } => point,
            _ => not_ported("the base point of a geometry that is not a line"),
        }
    }

    /// `line_direction(true, true)` (slot 52) of a line: the direction after `D3U_normalise`.
    fn line_direction(&self, g: Id<GNode>) -> Vec2 {
        if self.reads_application(g) {
            let [x, y] = self.s.app.line_direction(self.s.geometry(g).app);
            return Vec2::new(x, y).normalised();
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Line { direction, .. } => direction.normalised(),
            _ => not_ported("the direction of a geometry that is not a line"),
        }
    }

    /// `circle_centre(true)` (slot 53) of a circle.
    fn centre(&self, g: Id<GNode>) -> Vec2 {
        if self.reads_application(g) {
            let [x, y] = self.s.app.circle_center(self.s.geometry(g).app);
            return Vec2::new(x, y);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Circle { centre, .. } => centre,
            _ => not_ported("the centre of a geometry that is not a circle"),
        }
    }

    /// `circle_radius(true)` (slot 54) of a circle.
    fn radius(&self, g: Id<GNode>) -> f64 {
        if self.reads_application(g) {
            return self.s.app.circle_radius(self.s.geometry(g).app);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Circle { radius, .. } => radius,
            _ => not_ported("the radius of a geometry that is not a circle"),
        }
    }

    /// `value(true)` (slot 169): the position of a point, or the centre of a circle.
    fn position_of(&self, g: Id<GNode>) -> Vec2 {
        match self.s.geometry(g).kind {
            GeometryKind::POINT => self.point(g),
            GeometryKind::CIRCLE => self.centre(g),
            kind => not_ported(&format!("the position (slot 169) of the geometry type {}", kind.0)),
        }
    }

    /// The application pointer of the geometry of `g` (`app_frustum_pointer`, +40), with the stop of a null pointer:
    /// the frustum wrappers of the circle then call the application with a null pointer.
    fn app_of(&self, g: Id<GNode>) -> dcm_types::AppPtr {
        let app = self.s.geometry(g).app;
        if app == dcm_types::AppPtr::NULL {
            not_ported("a frustum question of a circle with no application pointer");
        }
        app
    }

    /// The g nodes in the sequence of `xmit_gnodes` (0x348be0) for the sorted array `nodes` of `set_lists`. The
    /// variables (`this` +152, +144) come after the plain nodes, then the members of the sets, then the splines, the
    /// conics, and the sets and patterns at the end. The port has the plain nodes: each other kind stops.
    fn g_order(&self, nodes: &[Id<GNode>]) -> Vec<Id<GNode>> {
        for &g in nodes {
            let geometry = self.s.geometry(g);
            if geometry.type_bit & SET_TYPES != 0 || matches!(geometry.kind.0, 16 | 17 | 25) {
                not_ported("the sets and the patterns of xmit_gnodes (0x348be0)");
            }
            if matches!(geometry.kind.0, 5 | 6) {
                not_ported("the splines and the conics of xmit_gnodes (0x348be0)");
            }
            if self.s.g_nodes[g].original_set.is_some() {
                not_ported("the members of a set of xmit_gnodes (0x348be0)");
            }
        }
        // The variables (+152) with no dimension (+528) come after the plain nodes (the loop at LABEL_34). A
        // variable of an interpolation condition (+536) has no form in the port.
        let free = self
            .variables
            .iter()
            .copied()
            .filter(|&v| self.s.is_public_variable(v) && self.s.public_variable(v).dimension.is_none());
        nodes.iter().copied().chain(free).collect()
    }

    /// `xmit_gnodes(globals)` (0x348be0) for the g nodes of `set_lists` in the sequence of their creation numbers,
    /// then the free variables.
    pub(super) fn g_nodes(&mut self, nodes: &[Id<GNode>]) {
        for g in self.g_order(nodes) {
            if self.s.is_variable_g(g) {
                // Slot 310 (`variable_g`) gives the node: `write_variable(v, position, row)`, its integer, and the
                // separator.
                let position = self.next_position();
                let row = self.next_row();
                self.write_variable(g, position, row);
                self.lines.entry_int("FDEBUG_INT", self.s.g_nodes[g].number);
                self.lines.separator();
                continue;
            }
            let geometry = self.s.geometry(g);
            if geometry.type_bit & NOT_GEOMETRY != 0 {
                not_ported("a node that is not a geometry and not a variable of xmit_gnodes (0x348be0)");
            }
            match geometry.kind.0 {
                0 => self.point_node(g),
                1 => self.line_node(g),
                2 | 12 => self.circle_node(g),
                kind => not_ported(&format!(
                    "the g node of the geometry type {kind} of xmit_gnodes (0x348be0)"
                )),
            }
        }
    }

    /// The point of `xmit_gnodes` (case 0): `CLASS POINT`, its value, and the `CLASS VERTEX` of the node.
    fn point_node(&mut self, g: Id<GNode>) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS POINT", tag);
        let value = self.point(g);
        self.lines.entry_vector("FVALUE", [value.x, value.y]);
        self.lines.separator();
        self.set_tag(Tagged::G(g), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS VERTEX", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FMY_POINT TAG", self.tag - 2);
        self.write_common(g);
        self.lines.separator();
    }

    /// The line of `xmit_gnodes` (case 1): `CLASS LINE`, its base point and direction, and the `CLASS BOUNDED_LINE`.
    fn line_node(&mut self, g: Id<GNode>) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS LINE", tag);
        let point = self.line_point(g);
        self.lines.entry_vector("FBASE_POINT", [point.x, point.y]);
        let direction = self.line_direction(g);
        self.lines.entry_vector("FDIRECTION", [direction.x, direction.y]);
        self.lines.separator();
        self.set_tag(Tagged::G(g), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS BOUNDED_LINE", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FMY_LINE TAG", self.tag - 2);
        self.write_common(g);
        self.lines.separator();
    }

    /// The circle of `xmit_gnodes` (the cases 2 and 12): `CLASS CIRCLE`, its centre and radius, the two answers of the
    /// application, and the `CLASS ARC`.
    fn circle_node(&mut self, g: Id<GNode>) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS CIRCLE", tag);
        let centre = self.centre(g);
        self.lines.entry_vector("FCENTRE", [centre.x, centre.y]);
        self.lines.entry_vector("FDIRECTION", [1.0, 0.0]);
        let radius = self.radius(g);
        self.lines.entry_double("FRADIUS", radius);
        // `DCM2_frustum_wrapper::circle_allow_zero_radius` (0x55d2a0): the geometry has no PGM pointer, thus the
        // frustum slot 136 with the application pointer.
        let zero = self.s.app.circle_allow_zero_radius(self.app_of(g)).0;
        let text = text_or_stop(texts::DCM_allow_zero_radius(zero), "DCM_allow_zero_radius", zero);
        self.lines.entry_text("ALLOW_ZERO_RADIUS", text);
        // `DCM2_frustum_wrapper::circle_allow_inversion` (0x55d780), because `set_lists` set the byte +172.
        let inversion = self.s.app.circle_allow_inversion(self.app_of(g)).0;
        let text = text_or_stop(
            texts::DCM_allow_circle_inversion(inversion),
            "DCM_allow_circle_inversion",
            inversion,
        );
        self.lines.entry_text("ALLOW_CIRCLE_INVERSION", text);
        self.lines.separator();
        self.set_tag(Tagged::G(g), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS ARC", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FCIRCLE TAG", self.tag - 2);
        self.write_common(g);
        self.lines.separator();
    }

    /// `write_variable(v, position, row)` (0x342b10) of a free variable: the `CLASS POINT` of its place in the picture,
    /// and the `CLASS VARIABLE` with its labels, its status, its name, and its value.
    ///
    /// The place is (100, 128 − 6 · row). The value is `DCM2_variable_g_node::value` (0xb7d720), which reads
    /// `DCM2_variable::value(true)` (0xb7baa0): with the manager globals byte +146 set, a variable of the application
    /// asks `variable_start_value` (frustum slot 64), and an internal variable gives its value of the apply state 0.
    fn write_variable(&mut self, v: Id<GNode>, position: i32, row: i32) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS POINT", tag);
        self.lines.entry_vector("FVALUE", [100.0, 128.0 - f64::from(row) * 6.0]);
        self.lines.separator();
        self.set_tag(Tagged::G(v), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS VARIABLE", tag);
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        let app = self.s.geometry(v).app;
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let (bias, weight) = self.resolving_bias(v);
        if bias & !2 == 0 {
            let value = if bias == 0 { 1 } else { 2 };
            let text = text_or_stop(texts::DCM_transform_bias(value), "DCM_transform_bias", value);
            self.lines.entry_text("TRANSFORM_BIAS", text);
            self.lines.entry_double("TRANSFORM_BIAS_VALUE", weight);
        }
        let label = self.label(crate::system::delete::v_handle(v));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::V(v)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        self.write_g_status(v);
        let name = format!("v{}", self.variable_index(v));
        self.lines.entry_text("FNAME", &name);
        self.lines.entry_int("FPOINT TAG", self.tag - 2);
        let value = if self.reads_application(v) {
            self.s.app.variable_start_value(app)
        } else {
            self.s.public_variable(v).value_in(ApplyState(0))
        };
        self.lines.entry_double("FVALUE", value);
    }

    /// `write_g_node_common(g)` (0x33dc40): the integer of the node, the number of its partition, and its handle.
    fn write_common(&mut self, g: Id<GNode>) {
        let number = self.s.g_nodes[g].number;
        let partition = self.partition_number(self.s.partition_of(g));
        let handle = self.handle(g_handle(g));
        self.lines.entry_int("FDEBUG_INT", number);
        self.lines.entry_int("FPARTITION", partition);
        self.lines.entry_int("NODE_HANDLE", handle);
    }

    /// The integer +48 of a partition during the writer: its place in the partition list of the manager, from 1
    /// (`debug_xmit_ostream`, 0x694160).
    fn partition_number(&self, p: Id<crate::system::Partition>) -> i32 {
        let index =
            self.s.partition_list.iter().position(|&q| q == p).unwrap_or_else(|| {
                not_ported("a node of a partition that is not in the partition list of the manager")
            });
        i32::try_from(index + 1).unwrap_or(i32::MAX)
    }

    /// `write_entry("STATUS", g, status)` (0x339cc0): the public status and the internal status of the apply state 0.
    /// The public status `G_UNDER_DEFINED` adds the line of its bits.
    fn write_g_status(&mut self, g: Id<GNode>) {
        let node = &self.s.g_nodes[g];
        let (status, internal, underdefined) = (node.status, node.s_status[status_slot(0)], node.underdefined);
        let internal_text = text_or_stop(node_status_text(internal), "DCM2_node_status", internal);
        if self.status_version() != 0 || !(6..=8).contains(&status) {
            let public = text_or_stop(g_status_text(status), "g_node_status", status);
            self.lines.entry(&format!("STATUS {public} ({internal_text})"));
        } else {
            // The original writes no closing parenthesis here (0x339e7c, then " \n").
            self.lines.entry(&format!("STATUS G_NOT_CONSISTENT ({internal_text}"));
        }
        if status == G_UNDER_DEFINED {
            self.lines
                .entry_text("V62 UNDERDEFINED STATUS", &underdefined_text(underdefined));
        }
    }

    /// `write_bgeom(g, position)` (0x33b8b0): the position, the visibility, the picking tag, the statuses, the fixed
    /// state, the labels, and the resolving bias of a g node.
    fn write_bgeom(&mut self, g: Id<GNode>, position: i32) {
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        self.write_g_status(g);
        let fixed_state = self.s.g_nodes[g].fixed;
        let fixed = fixed_state == FixedState::FIXED && !self.s.fixing_by_lock(g);
        self.lines.entry_int("FIXED", i32::from(fixed));
        if fixed_state == FixedState::FROZEN {
            self.lines.entry_int("FROZEN", 1);
        }
        let app = self.s.geometry(g).app;
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let (bias, weight) = self.resolving_bias(g);
        if bias & !2 == 0 {
            // `write_entry(name, DCM2_res_bias)` (0x338230): 0 is `DCM_TRANSFORM_BIAS_CHANGE`, 2 is `..._DONT_CHANGE`.
            let value = if bias == 0 { 1 } else { 2 };
            let text = text_or_stop(texts::DCM_transform_bias(value), "DCM_transform_bias", value);
            self.lines.entry_text("TRANSFORM_BIAS", text);
            self.lines.entry_double("TRANSFORM_BIAS_VALUE", weight);
        }
        let label = self.label(g_handle(g));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::G(g)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
    }

    /// `DCM2_g_node::resolving_bias(&weight)` (0x5f60d0) with the manager globals byte +146 set: the `DCM2_res_bias`
    /// and the weight. A free geometry of the application asks the frustum (slot 298, `g_transform_bias`), and the
    /// answer maps through `CSWTCH_2420` (0xb99e48: 0 to 1, 1 to 0, 2 to 2, else 1). A system node, a fixed node, or
    /// an internal geometry reads its record (+520): 1 with no record. A type outside 0xF047F and 26 asks slot 310
    /// (`variable_g`): a variable tests the internal flag of its own geometry, and slot 298 of a public variable asks
    /// `v_transform_bias` (`enquire_transform_bias_data_from_frustum`, 0xb7f390). Each other type reads its record.
    fn resolving_bias(&self, g: Id<GNode>) -> (i32, f64) {
        let node = &self.s.g_nodes[g];
        let geometry = self.s.geometry(g);
        let own = geometry.type_bit & 0x000F_047F != 0 || geometry.kind.0 == 26;
        let variable = !own && self.s.is_variable_g(g);
        let asks = !self.s.system_node(g)
            && node.fixed != FixedState::FIXED
            && (own || variable)
            && !self.s.geometry_internal(g);
        if !asks {
            return node.active_bias.map_or((1, 0.0), |(kind, weight)| (kind, weight));
        }
        let (bias, weight) = if variable {
            if !self.s.is_public_variable(g) {
                not_ported("slot 298 of a variable that is not a public variable in resolving_bias (0x5f60d0)");
            }
            self.s.app.v_transform_bias(geometry.app)
        } else {
            self.s.app.g_transform_bias(geometry.app)
        };
        let mapped = match bias.0 {
            0 => 1,
            1 => 0,
            2 => 2,
            _ => 1,
        };
        (mapped, weight)
    }

    /// `xmit_dnodes(globals)` (0x33dda0) for the d nodes of `set_lists` in the sequence of their creation numbers.
    pub(super) fn d_nodes(&mut self, nodes: &[Id<DNode>]) {
        for &d in nodes {
            let node = &self.s.d_nodes[d];
            if node.kind.0 == 17 {
                not_ported("the EQUAL_PARAMETER d nodes (type 17) of xmit_dnodes (0x33dda0)");
            }
            let g1 = self.s.initial_g_node(node.bonds[0]);
            let g2 = self.s.initial_g_node(node.bonds[1]);
            if [g1, g2].iter().any(|&g| self.s.geometry(g).kind.0 == 13) {
                not_ported("a d node of a variable of xmit_dnodes (0x33dda0)");
            }
            if self.s.p_nodes.by_bond.contains_key(&node.bonds[0])
                || self.s.p_nodes.by_bond.contains_key(&node.bonds[1])
            {
                not_ported("the p nodes of a d node of xmit_dnodes (0x33dda0)");
            }
            if node.data.help_points.iter().any(|&h| h) {
                not_ported("the help points of a d node (xmit_help_point, 0x33a550)");
            }
            if crate::numeric::cache::a_dimension(node.kind) {
                not_ported(
                    "the dimension of xmit_dnodes (0x33dda0): the near points (DCM2_gm_near_point) and the box of the \
                     model",
                );
            }
            let number = node.number;
            self.write_dimension(d, number);
        }
    }

    /// `write_dimension(d, &position, number, expression, globals, null, null)` (0x33d2c0) of a constraint (not
    /// `a_dimension`): [`Self::write_constraint`], then the integers of the node and of its bonds.
    fn write_dimension(&mut self, d: Id<DNode>, number: i32) {
        let position = self.next_position();
        self.write_constraint(d, position);
        let node = &self.s.d_nodes[d];
        let (h1, h2) = (self.s.bonds[node.bonds[0]].number, self.s.bonds[node.bonds[1]].number);
        let partition = self.partition_number(self.s.partition_of_d(d));
        self.lines.entry_int("FDEBUG_INT", number);
        self.lines.entry_int("FDEBUG_H_INT1", h1);
        self.lines.entry_int("FDEBUG_H_INT2", h2);
        self.lines.entry_int("FPARTITION", partition);
        self.lines.separator();
    }

    /// The value of the dimension data `data` of a node with the application pointer `app`
    /// (`DCM2_dimension_data::value`, 0x384310, with the byte +146 set).
    fn data_value(&self, data: &DimensionData, app: dcm_types::AppPtr) -> f64 {
        if !data.has_value() {
            return 0.0;
        }
        if data.has_app {
            if data.flags & flags::VALUE_ARGUMENT != 0 {
                not_ported("the value of a dimension of the PGM (DCM2_frustum_wrapper::dimension_value, 0x55e390)");
            }
            return self.s.app.dimension_value(app);
        }
        data.value()
    }

    /// The `CLASS DCM_IDIMENSION` and `CLASS DIMENSION_INFO` blocks of `write_constraint` (0x33bde0).
    fn write_idimension(&mut self, data: &DimensionData, app: dcm_types::AppPtr) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS DCM_IDIMENSION", tag);
        self.lines.entry_int("TYPE", data.kind.0);
        let value = self.data_value(data, app);
        self.lines.entry_double("VALUE", value);
        self.lines
            .entry_int("DIMENSION_IS_POSITIVE", i32::from((data.flags >> 29) & 1 != 0));
        self.lines.separator();
        let tag = self.next_tag();
        self.lines.entry_int("CLASS DIMENSION_INFO", tag);
        self.lines.entry_int("FDCM_IDIM TAG", self.tag - 2);
        self.lines.separator();
    }

    /// `write_constraint(d, position)` (0x33bde0) of a plain constraint: the dimension blocks, the class, the
    /// alignment, the position, the status, the tags of the ends, and the labels.
    fn write_constraint(&mut self, d: Id<DNode>, position: i32) {
        let node = &self.s.d_nodes[d];
        let (data, app, kind, bonds) = (node.data, node.app, node.kind.0, node.bonds);
        let plain = node.equal_derivative.is_none()
            && node.normal.is_none()
            && node.star.is_none()
            && node.equal.is_none()
            && node.extra == [None, None]
            && node.internal.is_none()
            && !matches!(kind, 9 | 13 | 14 | 16 | 26 | 30 | 31 | 38)
            && self.s.patterned_d(d).is_none();
        if !plain {
            not_ported(&format!("write_constraint (0x33bde0) of the d node of the type {kind}"));
        }
        self.write_idimension(&data, app);
        self.set_tag(Tagged::D(d), self.tag);
        let g1 = self.s.initial_g_node(bonds[0]);
        let g2 = self.s.initial_g_node(bonds[1]);
        let g2_not_geometry = self.s.geometry(g2).type_bit & NOT_GEOMETRY != 0;
        let tag = self.next_tag();
        self.lines.entry_int(
            if g2_not_geometry {
                "CLASS PARA_VAR_DEPENDENCE"
            } else {
                "CLASS CONSTRAINT"
            },
            tag,
        );
        let handle = self.handle(d_handle(d));
        self.lines.entry_int("NODE_HANDLE", handle);
        self.s.d_nodes[d].number = self.tag - 1;
        self.write_alignment(d, &data, app);
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 0);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        self.write_d_status(d);
        self.lines.entry_int("FEND_1 TAG", self.g_tag(g1));
        if g2_not_geometry {
            self.lines.entry_int("VAR TAG", self.g_tag(g2));
        } else {
            self.lines.entry_int("FEND_2 TAG", self.g_tag(g2));
        }
        self.lines.entry_int("FDIMENSION TAG", self.tag - 3);
        self.lines.entry_int("FDIMENSION_INFO TAG", self.tag - 2);
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let label = self.label(d_handle(d));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::D(d)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        let variable = self.s.dimension_variables.contains_key(&d);
        if kind <= 1 && !variable {
            self.write_rigid(&data, app, self.s.d_nodes[d].rigid);
        }
    }

    /// The `FRIGID` line of a dimension with no variable: `DCM2_dimension_data::dimension_rigid` (0x385f60) asks the
    /// application for a node with an application pointer. A value of the PGM with the rigid bit also gives the line.
    fn write_rigid(&mut self, data: &DimensionData, app: dcm_types::AppPtr, rigid_bit: bool) {
        let rigid = if data.has_app {
            self.s.app.dimension_rigid(app).0
        } else {
            data.rigidity
        };
        if rigid == 1 || (data.flags & flags::VALUE_ARGUMENT != 0 && rigid_bit) {
            self.lines.entry_text("FRIGID", "DCM_DIMENSION_RIGID");
        }
    }

    /// The `ALIGNMENT` line of `write_constraint`: the tangent alignment of a TANGENT (7), and the pp alignment of a
    /// d node that implies an aligned parallel or is directly pp aligned (`DCM2_d_node_util::directly_pp_aligned`,
    /// 0x417400: PARALLEL, PERPENDICULAR, and SYMMETRIC). A NORMAL (18) stops.
    fn write_alignment(&mut self, d: Id<DNode>, data: &DimensionData, app: dcm_types::AppPtr) {
        let kind = self.s.d_nodes[d].kind.0;
        if kind == 7 {
            let value = if data.has_app {
                self.s.app.tangent_alignment(app).0
            } else {
                data.alignments[2]
            };
            // `write_entry(name, DCM_tan_alignment)` (0x339370): its own texts. A value of no case writes nothing.
            let text = match value {
                0 => "ALIGNMENT_POSITIVE",
                1 => "ALIGNMENT_NEGATIVE",
                2 => "ALIGNMENT_CURRENT",
                3 => "ALIGNMENT_FREE",
                _ => return,
            };
            self.lines.entry_text("ALIGNMENT", text);
            return;
        }
        if kind == 18 {
            not_ported("the normal alignment of write_constraint (0x33bde0)");
        }
        if self.s.imply_aligned_parallel(d) || matches!(kind, 4 | 5 | 9) {
            // `DCM2_dimension_data::pp_alignment` (0x385d50): the frustum with no internal source (+136).
            let value = if data.has_app && data.internal_source.is_none() {
                self.s.app.dimension_alignment(app).0
            } else {
                data.alignments[0]
            };
            let text = text_or_stop(texts::DCM_alignment(value), "DCM_alignment", value);
            self.lines.entry_text("ALIGNMENT", text);
        }
    }

    /// `write_entry("STATUS", v, status)` (0x33a0b0): the public status and the internal status of a d node.
    fn write_d_status(&mut self, d: Id<DNode>) {
        let node = &self.s.d_nodes[d];
        let (status, internal) = (node.status, node.s_status[status_slot(0)]);
        self.write_v_status(status, internal);
    }

    /// The status line of a v node: `STATUS public (internal)`, or the form of a status from 6 to 8 with the typed
    /// option 10060 equal to 0.
    fn write_v_status(&mut self, status: i32, internal: i32) {
        let internal_text = text_or_stop(node_status_text(internal), "DCM2_node_status", internal);
        if self.status_version() != 0 || !(6..=8).contains(&status) {
            let public = text_or_stop(texts::d_node_status(status), "d_node_status", status);
            self.lines.entry(&format!("STATUS {public} ({internal_text})"));
        } else {
            self.lines.entry(&format!("STATUS D_NOT_CONSISTENT ({internal_text})"));
        }
    }

    /// `xmit_rnodes(globals)` (0x33ef30) for the r nodes of `set_lists` in the sequence of their creation numbers.
    pub(super) fn r_nodes(&mut self, nodes: &[Id<RNode>]) {
        for &r in nodes {
            let node = &self.s.r_nodes[r];
            let kind = node.kind.0;
            if kind > 31 {
                not_ported(&format!("the r node of the type {kind} of xmit_rnodes (0x33ef30)"));
            }
            self.radius_node(r);
        }
    }

    /// `write_expression(v)` (0x33bbc0): for a node with a variable (`variable_g`), the `CLASS EXPRESSION` with the
    /// name of the variable. The result is the tag of the class, or 0 with no variable.
    fn write_expression(&mut self, variable: Option<Id<GNode>>) -> i32 {
        let Some(v) = variable else {
            return 0;
        };
        let name = format!("v{}", self.variable_index(v));
        let tag = self.next_tag();
        self.lines.entry_int("CLASS EXPRESSION", tag);
        self.lines.entry_text("EXPRESSION", &name);
        self.lines.separator();
        tag
    }

    /// The r node of `xmit_rnodes` with a type up to 31: the expression of its variable, the point of its centre,
    /// the dimension blocks, and the `CLASS DIMENSION`. A variable adds the lines `FEXPRESSION TAG` and
    /// `FVAR_DEBUG_INT` (the integer of the variable), and the node has no `FRIGID` line.
    fn radius_node(&mut self, r: Id<RNode>) {
        let node = &self.s.r_nodes[r];
        let (number, g, data, app, kind) = (node.number, node.g_node, node.data, node.app, node.kind.0);
        let variable = node.variable;
        let hr_number = self.s.radius_bonds[node.bond].number;
        let expression = self.write_expression(variable);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS POINT", tag);
        let bits = self.s.geometry(g).type_bit;
        if bits & NOT_GEOMETRY == 0 && bits & WITH_POSITION != 0 {
            let value = self.position_of(g);
            self.lines.entry_vector("FVALUE", [value.x, value.y]);
        } else {
            self.lines.entry("FVALUE 0.0 0.0");
        }
        self.lines.separator();
        let tag = self.next_tag();
        self.lines.entry_int("CLASS DCM_IDIMENSION", tag);
        self.lines.entry_int("TYPE", kind);
        let value = self.data_value(&data, app);
        self.lines.entry_double("VALUE", value);
        self.lines.separator();
        let tag = self.next_tag();
        self.lines.entry_int("CLASS DIMENSION_INFO", tag);
        self.lines.entry_int("FDCM_IDIM TAG", self.tag - 2);
        self.lines.separator();
        self.set_tag(Tagged::R(r), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS DIMENSION", tag);
        self.s.r_nodes[r].number = self.tag - 1;
        let position = self.next_position();
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        self.lines.entry_int("FEND_1 TAG", self.g_tag(g));
        self.lines.entry_int("FDIMENSION TAG", self.tag - 3);
        self.lines.entry_int("FDIMENSION_INFO TAG", self.tag - 2);
        self.lines.entry_int("FCENTRE TAG", self.tag - 4);
        self.lines.entry_double("RATIO", 0.5);
        let handle = self.handle(r_handle(r));
        self.lines.entry_int("NODE_HANDLE", handle);
        match kind {
            10 => self.lines.entry_double("DISTANCE", 0.0),
            11 => self.lines.entry_double("DISTANCE", core::f64::consts::FRAC_PI_2),
            _ => {
                if kind == 27 {
                    self.lines.entry_int("FANTICLOCKWISE", 1);
                }
                let value = self.data_value(&data, app);
                self.lines.entry_double("DISTANCE", value);
            }
        }
        if expression != 0 {
            self.lines.entry_int("FEXPRESSION TAG", expression);
        }
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let label = self.label(r_handle(r));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::R(r)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        self.lines.entry_int("FDEBUG_INT", number);
        self.lines.entry_int("FDEBUG_HR_INT", hr_number);
        if let Some(v) = variable {
            self.lines.entry_int("FVAR_DEBUG_INT", self.s.g_nodes[v].number);
        }
        let partition = self.partition_number(self.s.partition_of_r(r));
        self.lines.entry_int("FPARTITION", partition);
        if variable.is_none() {
            let rigid = if data.has_app {
                self.s.app.dimension_rigid(app).0
            } else {
                data.rigidity
            };
            if rigid == 1 {
                self.lines.entry_text("FRIGID", "DCM_DIMENSION_RIGID");
            }
        }
        self.lines.separator();
    }
}

/// The equation writers of `xmit_enodes` (0x3449d0).
impl<F: Application> Writer<'_, '_, F> {
    /// `xmit_enodes(globals)` (0x3449d0) for the e nodes of `set_lists` in the sequence of their creation numbers: a
    /// linear equation (e node slot 154, `linear_equation`, which a `DCM2_linear_equation` gives, 0x45d870) takes the next
    /// position and the next row for [`Self::write_linear_equation`]. Then the integer of the node, the number of
    /// its partition, its handle, and the separator.
    ///
    /// # Panics
    ///
    /// For a non-linear equation (`write_non_linear_equation`, 0x343760) and for an inequality
    /// (`write_inequality`, 0x3445d0, and `write_linear_inequality`, 0x342780): these writers have no port (task
    /// B.7, part b).
    pub(super) fn e_nodes(&mut self, nodes: &[Id<ENode>]) {
        for &e in nodes {
            match self.s.e_nodes[e].equation.kind {
                EType::LINEAR | EType::RIGID_LINEAR => {
                    let position = self.next_position();
                    let row = self.next_row();
                    self.write_linear_equation(e, position, row);
                }
                EType::NON_LINEAR => not_ported("write_non_linear_equation (0x343760) of xmit_enodes"),
                kind => not_ported(&format!(
                    "the inequality of the e type {} of xmit_enodes (0x3449d0)",
                    kind.0
                )),
            }
            let number = self.s.e_nodes[e].number;
            let partition = self.partition_number(self.s.partition_of_e(e));
            let handle = self.handle(crate::system::delete::e_handle(e));
            self.lines.entry_int("FDEBUG_INT", number);
            self.lines.entry_int("FPARTITION", partition);
            self.lines.entry_int("NODE_HANDLE", handle);
            self.lines.separator();
        }
    }

    /// `write_linear_equation(e, position, row)` (0x3423d0): the `CLASS EQUATION` with its status, its place
    /// (100, 128 − 6 · row), its labels, the list `TERMS` and the expression of [`Self::expression`], and the given
    /// flags of the constant, of the pointer, and of each coefficient.
    fn write_linear_equation(&mut self, e: Id<ENode>, position: i32, row: i32) {
        self.set_tag(Tagged::E(e), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS EQUATION", tag);
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        let node = &self.s.e_nodes[e];
        let (equation, status, internal) = (node.equation, node.status, node.s_status[status_slot(0)]);
        // Slot 158 (`explicitly_rigid_linear_equation`): the type 3 of the `DCM2_linear_equation` (0x45d880).
        self.lines
            .entry_int("RIGID_LINEAR_EQN", i32::from(equation.kind == EType::RIGID_LINEAR));
        self.write_v_status(status, internal);
        self.lines.entry_vector("FPOSITION", [100.0, f64::from(128 - 6 * row)]);
        self.lines.entry_pointer("USER_LABEL", equation.app.addr());
        let label = self.label(crate::system::delete::e_handle(e));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::E(e)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        self.lines.list_head("TERMS");
        let expression = self.expression(e);
        self.lines.list_end();
        self.lines.entry_double("FCONST", expression.constant);
        self.lines.entry_text("FSTRING", &format!("{}=0", expression.text));
        self.lines
            .entry_int("FGIVEN_CONSTANT", i32::from(equation.flags & 1 != 0));
        self.lines
            .entry_int("FGIVEN_POINTER", i32::from(equation.flags & 2 != 0));
        self.lines.entry_text("FGIVEN_COEFF", &expression.given);
    }

    /// `get_expression(e, text, &constant, given)` (0x342060): for each term of the stack (+240) from the index 0 whose
    /// variable (slot 309) is not a system node (slot 55), the coefficient c, the list items c and the tag of the
    /// variable, and the term of the text: `vk`, `-vk`, or `c*vk` (`%.16g`), with `+` before a term that is not the
    /// first and does not start with `-`. `k` is the place of the variable in the array of the variables. The given
    /// text adds `1 ` for a coefficient with no application pointer (`number_given`, 0x2d6310), else `0 `. A test of c
    /// against ±1 uses the angular resolution (manager globals +96).
    ///
    /// The constant k is the value of the equation (slot 20, `DCM2_linear_equation::value`, 0x45c860), times 180/π
    /// for an angle equation (slot 153). The text adds k with `%+.16g` unless the constant is given (+20 bit 0) and
    /// |k| is not more than the angular resolution.
    ///
    /// The manager globals byte +146 is set: a coefficient with an application pointer asks
    /// `equation_coefficient_value` (`DCM2_equation_coefficient::value`, 0x45d470) and adds its offset, and a constant
    /// that is not given asks `equation_constant_value` and adds the offset of the equation. O(t·n) in the terms and
    /// the variables.
    fn expression(&mut self, e: Id<ENode>) -> Expression {
        let node = &self.s.e_nodes[e];
        let (equation, terms) = (node.equation, node.terms.clone());
        let angular = self.s.globals.resolutions.angular;
        let mut text = String::new();
        let mut given = String::new();
        for (k, term) in terms.iter().enumerate() {
            let v = term.variable;
            if self.s.system_node(v) {
                continue;
            }
            if !self.s.is_variable_g(v) {
                not_ported("a term of a g node of a linear equation in get_expression (0x342060)");
            }
            let c = if term.app.is_null() {
                term.value
            } else {
                let v_app = self.s.geometry(v).app;
                self.s.app.equation_coefficient_value(equation.app, v_app, term.app) + term.offset
            };
            given.push_str(if term.app.is_null() { "1 " } else { "0 " });
            let index = self.variable_index(v);
            let part = if angular > (c - 1.0).abs() {
                format!("v{index}")
            } else if angular > (c + 1.0).abs() {
                format!("-v{index}")
            } else {
                format!("{}*v{index}", xmit_double_text(c))
            };
            if k != 0 && !part.starts_with('-') {
                text.push('+');
            }
            text.push_str(&part);
            self.lines.list_double(c);
            let tag = self.variable_tag(v);
            self.lines.list_int(tag);
        }
        let mut constant = if equation.flags & 1 == 0 && !equation.app.is_null() {
            self.s.app.equation_constant_value(equation.app) + equation.offset
        } else {
            equation.constant + equation.offset
        };
        if self.s.angle_equation(e) {
            constant *= 57.295_779_513_082_32;
        }
        if equation.flags & 1 == 0 || constant.abs() > angular {
            text.push_str(&xmit_signed_double_text(constant));
        }
        Expression { text, constant, given }
    }

    /// The tag of the variable `v` in the list `TERMS` (`get_expression`, 0x342060): the integer (+48) of the node of
    /// a dimension variable (`original_variable_v`, then slot 74 of the node), which its writer set to its class
    /// tag. Else the tag of the part parent of the original of `v` (slots 62 and 316), or 0.
    fn variable_tag(&self, v: Id<GNode>) -> i32 {
        match self.s.public_variable(v).dimension {
            Some(VNode::D(d)) => self.s.d_nodes[d].number,
            Some(VNode::R(r)) => self.s.r_nodes[r].number,
            None => self.g_tag(v),
        }
    }
}

/// The result of `get_expression` (0x342060).
struct Expression {
    /// The text of the terms and of the constant
    text: String,
    /// The constant k
    constant: f64,
    /// The given flag of each coefficient: `1 ` or `0 `
    given: String,
}

/// The text of the under-defined bits of `write_entry("STATUS", g, G_UNDER_DEFINED)` (0x339cc0, decompiled lines
/// 103 thru 128): the names of the set bits 0 thru 22 with `|` between them. A name that makes the count of the
/// characters more than 79 starts a new line `\n `. The value −1 gives an empty text. O(23).
#[must_use]
pub fn underdefined_text(bits: i32) -> String {
    let mut text = String::new();
    if bits == -1 {
        return text;
    }
    let mut count = 1_usize;
    let mut first = true;
    for i in 0..23 {
        let bit = 1_i32 << i;
        if bits & bit != bit {
            continue;
        }
        if !first {
            count += 1;
            text.push('|');
        }
        let name = texts::DCM_underdefined_g_status(bit).unwrap_or("");
        count += name.len();
        if count > 0x4F {
            count = 1;
            text.push_str("\n ");
        }
        text.push_str(name);
        first = false;
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_short_status_texts_agree_with_the_original() {
        assert_eq!(g_status_text(1), Some("G_FIXD"));
        assert_eq!(g_status_text(10), Some("G_WELL_DEFINED"));
        assert_eq!(node_status_text(12), Some("WELL_DEF"));
        assert_eq!(node_status_text(4), Some("BETWEEN_FIXD"));
        assert_eq!(node_status_text(17), None);
    }

    #[test]
    fn the_underdefined_bits_join_with_a_bar() {
        assert_eq!(underdefined_text(-1), "");
        assert_eq!(underdefined_text(0), "");
        assert_eq!(
            underdefined_text(1 | 16),
            "DCM_RADIUS_UNDERDEFINED|DCM_POSITION_UNDERDEFINED"
        );
        let long = underdefined_text(1 | 8 | 16 | 32);
        assert!(long.contains("\n "), "{long}");
    }
}
