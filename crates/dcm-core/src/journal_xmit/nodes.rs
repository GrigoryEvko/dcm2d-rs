//! The node writers of `DCM2_debug_xmit` (unit `dcm_xmit.cpp`): the display list (`xmit_dislis`, 0x33b4d0), the g
//! nodes (`xmit_gnodes`, 0x348be0), the d nodes (`xmit_dnodes`, 0x33dda0), the r nodes (`xmit_rnodes`, 0x33ef30), and
//! the e nodes (`xmit_enodes`, 0x3449d0).
//!
//! For `DCM_debug_xmit` ([`Source::Query`]), the writers read the values of the application geometries in the apply
//! state 0 with the manager globals byte +146 set (the "query" argument of `set_lists`, 0x34a010). Thus each value
//! read of a geometry of the application calls the frustum: `DCM2_point::point_value` (0x5b7620),
//! `DCM2_line::line_base_point` (0x5b76c0), `DCM2_line::line_direction` (0x5b9fc0), `DCM2_circle::circle_centre`
//! (0x5b7750), and `DCM2_circle::circle_radius` (0x5b8b40) call `DCM2_geometry::*` of the base class, which asks the
//! application. The values of the dimensions (`DCM2_dimension_data::value`, 0x384310), the alignments, and the
//! rigidities also ask the application. The writers of the port make the same calls in the same sequence, thus the
//! log and the journal line numbers agree.
//!
//! For the transmit sections of the journal ([`Source::Present`]), the byte +146 is clear: each reader takes the data
//! of the library (the cache of a geometry with the transform of the present state of its partition, and the cached
//! fields of a dimension, of an equation, and of a variable). Only the readers that do not test the byte ask the
//! application: the scaling centre (`get_scaling_centre`, 0x560ed0) and the scale direction
//! (`external_aniso_scal_set_dir`, 0x5bb850).
//!
//! The port has the point, the line, the circle, the ellipse, the patterns, the splines and the conics (the module
//! `curves`), the constraints with no p node, and the radius dimensions. Each other part stops with a named panic
//! (task B.7, part b).

use d3u::geom::Vec2;
use d3u::journal::{xmit_double_text, xmit_signed_double_text};
use dcm_frustum::app::Application;
use dcm_types::handles::AnyNode;
use dcm_types::texts;

use super::{Lines, Source};
use crate::model::arena::Id;

mod curves;
use crate::model::dimension::{DimensionData, flags};
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::delete::{d_handle, g_handle, r_handle};
use crate::system::e_node::{ENode, EType};
use crate::system::edit::status_slot;
use crate::system::nodes::{DNode, FixedState, GNode, RNode, VNode};
use crate::system::p_node::{ASKED, PNode};
use crate::system::prepare::Box2;
use crate::system::queries::Walked;

/// The type bits of the nodes that are not geometries (0xA703800): the variables and the internal nodes.
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The type bits of the four set types (0x4000380).
const SET_TYPES: u32 = 0x0400_0380;
/// The type bits of the curves that `xmit_dnodes` and `xmit_help_point` test (0xD0070): the types 4, 5, 6, 16, 18,
/// and 19.
const CURVE_TYPES: u32 = 0x000D_0070;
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
    /// A p node of the help point of a d node end (`xmit_help_point`, 0x33a550)
    P(Id<PNode>),
}

/// The p node of an end of a d node in `xmit_dnodes` (0x33dda0): the p node of the bond of the end (h node +88), if
/// the flag 8 (+184) is set.
#[derive(Clone, Copy, Debug)]
struct EndPNode {
    /// The p node
    p: Id<PNode>,
    /// `TMP FIXED`: the fixed state of the p node (+248) is 0
    fixed: bool,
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
    /// The box of the model of `debug_xmit_ostream` (the box at g2 globals +16 during the writers): the `DISTANCE`
    /// line of a dimension reads its maximum side
    model_box: Box2,
    /// The argument `n` of the debug transmit file (+32): the count of the intervals of the sample points of a
    /// parametric curve
    samples: i32,
    /// The array of the g nodes of `set_lists` (+88, the count at +80) in the sequence of their creation numbers: the
    /// names of the geometries of a non-linear equation count in it
    g_array: Vec<Id<GNode>>,
    /// The source of the values (the byte +172)
    source: Source,
}

impl<'w, 'o, F: Application> Writer<'w, 'o, F> {
    /// Make the writer of `initialise` (0x337830): the counters +20, +24, and +28 start at 1, and the row counter +48
    /// at 0. `variables` is the array of the variables of `set_lists`, `model_box` the box of the model, `samples` the
    /// argument `n` of the debug transmit file, and `source` the source of the values (the query argument).
    pub(super) fn new(
        s: &'w mut System<F>,
        lines: &'w mut Lines<'o>,
        variables: Vec<Id<GNode>>,
        model_box: Box2,
        samples: i32,
        source: Source,
    ) -> Self {
        Self {
            s,
            lines,
            position: 1,
            tag: 1,
            picking: 1,
            tags: Vec::new(),
            row: 0,
            variables,
            model_box,
            samples,
            g_array: Vec::new(),
            source,
        }
    }

    /// `DCM2_debug_xmit::xmit_pgm_list(kind)` (0x348aa0): 1 with no PGM part (`manager` is `None`, the byte +173 is
    /// clear). Else slot 112 of the profile manager with the counters, and the result of the slot. O(1).
    ///
    /// The input buffer holds 0 and the counters +16, +20, +28, and +24 (`pshufd 0xB4`), and the output buffer 0 and
    /// four times −1 (`pcmpeqd`). After the call the counters +16, +20, +24, and +28 get the words 0, 1, 3, and 2 of
    /// the output (`pshufd 0xB4` again). The port has no counter +16 (`initialise` writes 0, and only the destructor
    /// reads it after the footer): its input is 0. Measured in the `pgm` seed 1779: with the mock, which writes nothing,
    /// the first geometry of the file after the PGM list 0x40 is `CLASS POINT -1`, then `CLASS VERTEX 0` and
    /// `POSITION -1`.
    pub(super) fn pgm_list(&mut self, manager: Option<&dyn crate::pgm::ProfileManager>, kind: u32) -> bool {
        let Some(manager) = manager else {
            return true;
        };
        let (result, out) = manager.xmit_pgm_list(kind, [0, self.position, self.picking, self.tag]);
        self.position = out[1];
        self.tag = out[3];
        self.picking = out[2];
        result
    }

    /// `true` if the manager globals byte +146 is set during the walks: the query of `DCM_debug_xmit`. Then each
    /// value of the application comes from the frustum.
    fn asks(&self) -> bool {
        self.source == Source::Query
    }

    /// The apply-transforms state of the reads of a node of the partition `p`: the state of the g2 globals of `p`.
    /// The reads of a geometry (`DCM2_geometry::transform`, 0x5b4480) take the g2 globals through the geometry +8, and
    /// the reads of the statuses (`DCM2_s_node::status`, 0x9d6f90) through the global data of the node (+56).
    /// `DCM2_g_node::update_globals` (0x5e36f0) writes the two pointers each time that the node goes into a list of a
    /// different partition (`DCM2_s_node::move_to_list`, 0x9d7780), thus they always give the g2 globals of the
    /// partition of the node. Only the g2 globals of the main partition get the state of a walk
    /// ([`Self::with_walk_state`]). O(1).
    fn state_of(&self, p: Id<crate::system::Partition>) -> ApplyState {
        self.s.partition_g2(p).apply_state
    }

    /// Run `walk` with the state of the g2 globals of the main partition that `xmit_gnodes` (0x348be0), `xmit_rnodes`
    /// (0x33ef30), and `xmit_enodes` (0x3449d0) give with `DCM2_apply_transforms(state, globals, true)` (0x5a6a30):
    /// `debug_xmit_ostream` (0x694160) gives them the g2 globals of the main partition (main +2400, then +256). The
    /// state is 0 for a query, else the present state. The destructor gives the old state back. The nodes of the
    /// other partitions keep the states of their own g2 globals: in api 1514 the circular pattern of a partition with
    /// the state 1 (after `DCM_degree_of_singularity`) writes the value of the state 1 in the query of
    /// `DCM_debug_xmit_opts2`. O(1) and the cost of `walk`.
    pub(super) fn with_walk_state(&mut self, walk: impl FnOnce(&mut Self)) {
        let main = self.s.main;
        let saved = self.s.partition_g2(main).apply_state;
        if self.asks() {
            self.s.set_partition_apply_state(main, ApplyState(0));
        }
        walk(self);
        self.s.set_partition_apply_state(main, saved);
    }

    /// `true` if a value read of the geometry of `g` gives the cached value with no transform: the query with the
    /// state 0 of the g2 globals of the partition of `g`. Else the read applies the transform of that state.
    fn reads_cache(&self, g: Id<GNode>) -> bool {
        self.asks() && self.view(g).state.0 == 0
    }

    /// The value `raw` of the application (the frustum read of the geometry of `g`) after the transform of the state
    /// of `g`: `DCM2_geometry::point_value` (0x5b70b0), `line_base_point` (0x5b71c0), `circle_centre` (0x5b72d0), and
    /// `ellipse_centre` (0x43e9d0) call `apply_transform_to` (0x5b6f50) after the frustum read in a state that is not 0.
    fn transformed_application_point(&self, g: Id<GNode>, raw: Vec2) -> Vec2 {
        let view = self.view(g);
        if view.state.0 == 0 {
            raw
        } else {
            self.s.bond_geometry(g).apply_transform_to(raw, &view)
        }
    }

    /// The slot of the internal statuses of a node of the partition `p` (`DCM2_s_node::status`, 0x9d6f90).
    fn status_slot_of(&self, p: Id<crate::system::Partition>) -> usize {
        status_slot(self.state_of(p).0)
    }

    /// The view of the reads of the geometry of `g` with no query: the state of the partition of `g`.
    fn view(&self, g: Id<GNode>) -> crate::construct::geometry::ViewContext {
        let r = &self.s.globals.resolutions;
        crate::construct::geometry::ViewContext {
            state: self.state_of(self.s.partition_of(g)),
            angular: r.angular,
            epsilon: r.relative,
            renorm: false,
        }
    }

    /// The geometry of `g` for a read with no query, with its view. A geometry with no cache (a part child) asks the
    /// application at each read: its readers record the reads in the read log of the thread, and
    /// [`System::xmit_into_journal`] sends them between the two comments of the section.
    fn present(
        &self,
        g: Id<GNode>,
    ) -> (
        crate::construct::geometry::BondGeometry<'_>,
        crate::construct::geometry::ViewContext,
    ) {
        (self.s.bond_geometry(g), self.view(g))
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
        self.asks() && !self.s.geometry_internal(g) && self.s.geometry(g).app != dcm_types::AppPtr::NULL
    }

    /// The value of a geometry with no frustum for the query in the state 0: the cached value with no transform.
    fn cached(&self, g: Id<GNode>) -> crate::model::geometry::GeometryValue {
        self.s
            .cached_value(g)
            .unwrap_or_else(|| not_ported("a value read of a geometry with no cache"))
    }

    /// `point_value(true)` (slot 50) of a point.
    fn point(&self, g: Id<GNode>) -> Vec2 {
        if self.reads_application(g) {
            let [x, y] = self.s.app.point_point(self.s.geometry(g).app);
            return self.transformed_application_point(g, Vec2::new(x, y));
        }
        if !self.reads_cache(g) {
            let (geometry, view) = self.present(g);
            return geometry.value(&view);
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
            return self.transformed_application_point(g, Vec2::new(x, y));
        }
        if !self.reads_cache(g) {
            let (geometry, view) = self.present(g);
            return geometry.line_base_point(&view);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Line { point, .. } => point,
            _ => not_ported("the base point of a geometry that is not a line"),
        }
    }

    /// `line_direction(true, true)` (slot 52) of a line: the direction after `D3U_normalise`. The frustum read of
    /// `DCM2_geometry::line_direction` (0x5b99e0) turns the direction with the rotation of a state that is not 0
    /// (`apply_tr_rotation_to`), then normalises it.
    fn line_direction(&self, g: Id<GNode>) -> Vec2 {
        if self.reads_application(g) {
            let [x, y] = self.s.app.line_direction(self.s.geometry(g).app);
            let view = self.view(g);
            let direction = if view.state.0 == 0 {
                Vec2::new(x, y)
            } else {
                self.s.bond_geometry(g).apply_rotation_to(Vec2::new(x, y), &view)
            };
            return direction.normalised();
        }
        if !self.reads_cache(g) {
            let (geometry, view) = self.present(g);
            return geometry.line_direction(&view, true, true);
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
            return self.transformed_application_point(g, Vec2::new(x, y));
        }
        if !self.reads_cache(g) {
            let (geometry, view) = self.present(g);
            return geometry.value(&view);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Circle { centre, .. } => centre,
            _ => not_ported("the centre of a geometry that is not a circle"),
        }
    }

    /// `circle_radius(true)` (slot 54) of a circle. The frustum read of `DCM2_geometry::circle_radius` (0x5b87d0) adds
    /// the offset 1 of a state that is not 0 (`apply_tr_offset_1_to`).
    fn radius(&self, g: Id<GNode>) -> f64 {
        if self.reads_application(g) {
            let radius = self.s.app.circle_radius(self.s.geometry(g).app);
            let view = self.view(g);
            return if view.state.0 == 0 {
                radius
            } else {
                self.s.bond_geometry(g).apply_offset_1_to(radius, &view)
            };
        }
        if !self.reads_cache(g) {
            let (geometry, view) = self.present(g);
            return geometry.radius(&view);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Circle { radius, .. } => radius,
            _ => not_ported("the radius of a geometry that is not a circle"),
        }
    }

    /// `value(true)` (slot 169): the position of a point, the base point of a line, or the centre of a circle.
    fn position_of(&self, g: Id<GNode>) -> Vec2 {
        match self.s.geometry(g).kind {
            GeometryKind::POINT => self.point(g),
            GeometryKind::LINE => self.line_point(g),
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => self.centre(g),
            // `DCM2_ellipse::value` (0x43eb00) is slot 55, `ellipse_centre(true)` (0x43ea70).
            GeometryKind::ELLIPSE => self.ellipse_centre(g),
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

    /// The g nodes in the sequence of `xmit_gnodes` (0x348be0) for the sorted array `nodes` of `set_lists`.
    ///
    /// The original fills an array from the two ends. From the start: the plain nodes (not a set or a pattern, not a
    /// member of a set, not a spline or a conic), the free variables (`this` +152, +144), and the members of the sets
    /// that are not splines or conics. From the end, thus in the opposite sequence: the sets and the patterns (the
    /// type bits 0x4000380, or the types 16, 17, and 25), the PGM loop parametrics (geometry slot 33, which is
    /// `false` with no PGM), the splines, and the conics. Thus the conics come after the members, then the splines,
    /// then the sets and the patterns, each group in the opposite sequence of the creation numbers. O(n).
    fn g_order(&self, nodes: &[Id<GNode>]) -> Vec<Id<GNode>> {
        let geometry_kind = |g: Id<GNode>| self.s.geometry(g).kind.0;
        let set_or_pattern =
            |g: Id<GNode>| self.s.geometry(g).type_bit & SET_TYPES != 0 || matches!(geometry_kind(g), 16 | 17 | 25);
        let member = |g: Id<GNode>| self.s.g_nodes[g].original_set.is_some();
        let curve = |g: Id<GNode>| matches!(geometry_kind(g), 5 | 6);
        let plain = nodes
            .iter()
            .copied()
            .filter(|&g| !set_or_pattern(g) && !member(g) && !curve(g));
        // The variables (+152) with no dimension (+528) come after the plain nodes (the loop at LABEL_34). A
        // variable of an interpolation condition (+536) has no form in the port.
        let free = self
            .variables
            .iter()
            .copied()
            .filter(|&v| self.s.is_public_variable(v) && self.s.public_variable(v).dimension.is_none());
        let members = nodes
            .iter()
            .copied()
            .filter(|&g| !set_or_pattern(g) && member(g) && !curve(g));
        let conics = nodes.iter().rev().copied().filter(|&g| geometry_kind(g) == 6);
        let splines = nodes.iter().rev().copied().filter(|&g| geometry_kind(g) == 5);
        let sets = nodes.iter().rev().copied().filter(|&g| set_or_pattern(g));
        plain
            .chain(free)
            .chain(members)
            .chain(conics)
            .chain(splines)
            .chain(sets)
            .collect()
    }

    /// `xmit_gnodes(globals)` (0x348be0) for the g nodes of `set_lists` in the sequence of their creation numbers,
    /// then the free variables.
    pub(super) fn g_nodes(&mut self, nodes: &[Id<GNode>]) {
        self.g_array = nodes.to_vec();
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
            let kind = geometry.kind.0;
            if geometry.type_bit & NOT_GEOMETRY != 0 && kind != 25 {
                not_ported("a node that is not a geometry and not a variable of xmit_gnodes (0x348be0)");
            }
            match kind {
                0 => self.point_node(g),
                1 => self.line_node(g),
                2 | 12 => self.circle_node(g),
                // `write_offsets_and_copies` gets the tags of the two blocks of the curve: the last two tags for the
                // ellipse and the parametric, and the results of `write_spline` and `write_conic`.
                3 => {
                    self.ellipse_node(g);
                    self.offsets_and_copies(g, (self.tag - 2, self.tag - 1));
                }
                16 => self.linear_pattern_node(g),
                17 => self.circular_pattern_node(g),
                25 => self.pattern_2d_node(g),
                // A copy node (slot 304) writes only the separator here (`write_entry` constprop 0x337060, the jump
                // at 0x349bb8 to LABEL_59), and its geometry is a copy parametric, thus no offsets and no copies:
                // `write_copy_parametrics` (0x345d40) of its original writes its blocks.
                4 if self.s.g_nodes[g].copy_of.is_some() => self.lines.separator(),
                4 => {
                    self.parametric_node(g);
                    self.offsets_and_copies(g, (self.tag - 2, self.tag - 1));
                }
                5 => {
                    let tags = self.spline_node(g);
                    self.offsets_and_copies(g, tags);
                }
                6 => {
                    let tags = self.conic_node(g);
                    self.offsets_and_copies(g, tags);
                }
                // The offset curves have no case: `write_parametric_offset` of their parent writes them.
                18..=21 => {}
                26 => self.relative_transform_node(g),
                7..=10 => self.set_node(g),
                kind => not_ported(&format!(
                    "the g node of the geometry type {kind} of xmit_gnodes (0x348be0)"
                )),
            }
        }
    }

    /// `write_relative_transform_node(g)` (0x341b10), the case 26 of `xmit_gnodes`. O(b) in the bonds of `g`.
    ///
    /// 1. The transform of the geometry: `DCM2_geometry::relative_transform(true)` (0x94a6a0). In the state 0 of the
    ///    writer it is the transform +392 with `normalise_rotation` (0xb14b70: (c, s) divided by its length).
    /// 2. `CLASS RELATIVE_TRANSFORM_GEOMETRY`, then `FVALUE`: the mean of the positions (slot 169) of the gact node and
    ///    the goth node of each star of the d nodes of the bonds of `g` (slot 279, `star_node`), or (0, 0) with no
    ///    star. The sum is divided only for more than one position.
    /// 3. `FTRANSFORM`: the list of m00, m01, m02, and m12 of `DCM2_transform_2d::output` (0xb16d80), and its first
    ///    scale factor. Then the separator.
    /// 4. The tag of `g` (if it has none), `CLASS RELATIVE_TRANSFORM`, `write_bgeom`, `FMY_GEOMETRY TAG`, the
    ///    `FTRANSFORM TYPE` of the code of the geometry (slot 184, `relative_transform_type`, 0x94a180), the integer,
    ///    the partition, the handle, and the separator.
    fn relative_transform_node(&mut self, g: Id<GNode>) {
        if self.view(g).state.0 != 0 {
            not_ported(
                "the relative transform (0x94a6a0) in a state that is not 0 (the transform of the state applies) in a \
                 transmit file",
            );
        }
        let geometry = self.s.geometry(g);
        let data = geometry
            .relative_transform
            .unwrap_or_else(|| not_ported("a relative transform node with no relative transform geometry"));
        let mut transform = data.transform;
        let length = d3u::maths::sqrt(transform.c * transform.c + transform.s * transform.s);
        transform.c /= length;
        transform.s /= length;
        let resolutions = self.s.globals.resolutions;
        let (m, _, _, _, scale, _) = transform.output(resolutions.relative, self.s.globals.linear_accuracy);
        let geometry_tag = self.next_tag();
        self.lines.entry_int("CLASS RELATIVE_TRANSFORM_GEOMETRY", geometry_tag);
        let mut sum = Vec2::ZERO;
        let mut count = 0_i32;
        let bonds = self.s.g_nodes[g].bonds;
        for h in crate::model::list::nodes_of(&self.s.bonds, &self.s.bond_lists, bonds) {
            let d = self.s.bonds[h].d_node;
            if let Some(star) = self.s.star_of_d(d) {
                let (gact, goth) = (self.s.gact_node(star), self.s.goth_node(star));
                sum = sum + self.curve_value(gact);
                sum = sum + self.curve_value(goth);
                count += 2;
            }
        }
        if count > 1 {
            // `D3U_vec2::operator/=` (0xb5c9e0): each part divided by the count.
            let n = f64::from(count);
            sum = Vec2::new(sum.x / n, sum.y / n);
        }
        self.lines.entry_vector("FVALUE", [sum.x, sum.y]);
        self.lines.list_head("FTRANSFORM");
        for value in [m[0][0], m[0][1], m[0][2], m[1][2], scale] {
            self.lines.list_double(value);
        }
        self.lines.list_end();
        self.lines.separator();
        self.set_tag(Tagged::G(g), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS RELATIVE_TRANSFORM", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FMY_GEOMETRY TAG", geometry_tag);
        let code = data.code;
        let text = text_or_stop(
            texts::DCM_relative_transform_transform_return(code),
            "DCM_relative_transform_transform_return",
            code,
        );
        self.lines.entry_text("FTRANSFORM TYPE", text);
        self.write_common(g);
        self.lines.separator();
    }

    /// The rigid set of `xmit_gnodes` (case 10): the tag of the node is the tag of its `CLASS SET` (`set_tag` with
    /// the tag + 1), then `write_set(g, position)` (0x3407c0), the integer, the partition, the handle, and the
    /// separator. O(m) in the members.
    ///
    /// `write_set`:
    ///
    /// 1. `CLASS SET_GEOM`, `POS` (`set_location`, 0x336f80: the mean of the positions, slot 169, of the members whose
    ///    geometry is not internal (slot 6), divided only for at least one), `DIR 0 1`, and the separator.
    /// 2. `CLASS SET`, the position, `VISIBLE 2`, `FVIS 1`, the picking tag, the status, `FIXED` (a fixed node that
    ///    is not fixed by a lock), `FROZEN 1` for a frozen node, `FSET_GEOM TAG`, the user label of its geometry, the
    ///    `DCM_LABEL`, and the text label.
    /// 3. The list `MEMBER TAGS`: for each member m of the member list (slot 26), its part parent; if that node is
    ///    not a system node (slot 55), is a geometry (not the type bits 0xA703800), and its original set
    ///    (`my_original_set`, 0x5e3d20) is null or this set, the tag of its part parent, or 0.
    ///
    /// A scalable set (case 7, `write_scalable_set`, 0x340c20) writes `CLASS SCALABLE_SET_GEOM` and `CLASS
    /// SCALABLE_SET`, no `FROZEN`, and after `FSET_GEOM TAG` the scaling centre: with the manager globals byte +146
    /// set, `DCM2_non_rigid_set::get_centre` (0x732d00) asks the application (`get_scaling_centre`, 0x560ed0) and
    /// keeps the answer (+688, +672). Its member list has no test of the original set. A uni- or a bi-scalable set
    /// (the cases 8 and 9, `write_uni_scalable_set` 0x3410f0 and `write_bi_scalable_set` 0x341600) has the class
    /// names `UNI_SCALABLE_SET` and `BI_SCALABLE_SET`, and adds `SCALE_DIRECTION` after `DIR`.
    ///
    /// # Panics
    ///
    /// For a scaling centre geometry (the code 2): the g node of the application pointer has no port (task B.7,
    /// part b).
    fn set_node(&mut self, g: Id<GNode>) {
        let kind = self.s.geometry(g).kind.0;
        let scalable = kind != 10;
        let (geometry_class, node_class) = match kind {
            7 => ("CLASS SCALABLE_SET_GEOM", "CLASS SCALABLE_SET"),
            8 => ("CLASS UNI_SCALABLE_SET_GEOM", "CLASS UNI_SCALABLE_SET"),
            9 => ("CLASS BI_SCALABLE_SET_GEOM", "CLASS BI_SCALABLE_SET"),
            _ => ("CLASS SET_GEOM", "CLASS SET"),
        };
        self.set_tag(Tagged::G(g), self.tag + 1);
        let position = self.next_position();
        let geometry_tag = self.next_tag();
        self.lines.entry_int(geometry_class, geometry_tag);
        let members = self.s.set_members(g);
        let mut sum = Vec2::ZERO;
        let mut count = 0_i32;
        for &m in &members {
            if !self.s.geometry_internal(m) {
                count += 1;
                sum = sum + self.curve_value(m);
            }
        }
        if count > 0 {
            let n = f64::from(count);
            sum = Vec2::new(sum.x / n, sum.y / n);
        }
        self.lines.entry_vector("POS", [sum.x, sum.y]);
        self.lines.entry_vector("DIR", [0.0, 1.0]);
        if matches!(kind, 8 | 9) {
            // Slot 77 (`uni_scalable_set_direction(true, true)`) or slot 78 (`bi_scalable_set_direction1(true,
            // true)`) of the geometry: `external_aniso_scal_set_dir(true, true)` (0x5bb850), which does not test the
            // byte +146. An internal geometry (slot 6) gives (1, 0), else the application answers
            // (`DCM_scale_direction`). A state that is not 0 turns the direction with the rotation of the state
            // (`apply_tr_rotation_to`). Then `D3U_vec2::normalise`.
            //
            // A set geometry with a cached direction (`DCM2_uni_scalable_set` 0x273e70 and `DCM2_bi_scalable_set`
            // 0x272fb0) gives the cache (+392) with no callback when the manager globals byte +146 is clear (no
            // query): the logs of the original have no `scale_direction` in the transmit of `DCM_journal_by_name`
            // (api seeds 2337, 3562, and 4267), but have one in the query of `DCM_debug_xmit`.
            let cached = self.s.g_nodes[g].app_set.as_deref().and_then(|d| d.direction);
            let direction = if let Some(cached) = cached.filter(|_| !self.asks() && !self.s.geometry_internal(g)) {
                let view = self.view(g);
                if view.state.0 == 0 {
                    cached
                } else {
                    let t = self.s.geometry(g).slots.read(view.state, view.angular, view.epsilon);
                    Vec2::new(
                        (t.s * cached.y) + (t.c * cached.x),
                        (t.c * cached.y) + ((-t.s) * cached.x),
                    )
                }
            } else {
                let direction = if self.s.geometry_internal(g) {
                    Vec2::new(1.0, 0.0)
                } else {
                    let (_, raw) = self.s.app.scale_direction(self.s.geometry(g).app);
                    Vec2::new(raw[0], raw[1])
                };
                let view = self.view(g);
                let direction = if view.state.0 == 0 {
                    direction
                } else {
                    self.s.bond_geometry(g).apply_rotation_to(direction, &view)
                };
                direction.normalised()
            };
            self.lines.entry_vector("SCALE_DIRECTION", [direction.x, direction.y]);
        }
        self.lines.separator();
        let tag = self.next_tag();
        self.lines.entry_int(node_class, tag);
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        self.write_g_status(g);
        let fixed_state = self.s.g_nodes[g].fixed;
        let fixed = fixed_state == FixedState::FIXED && !self.s.fixing_by_lock(g);
        self.lines.entry_int("FIXED", i32::from(fixed));
        if !scalable && fixed_state == FixedState::FROZEN {
            self.lines.entry_int("FROZEN", 1);
        }
        self.lines.entry_int("FSET_GEOM TAG", self.tag - 2);
        if scalable {
            self.set_scaling_centre(g);
        }
        let app = self.s.geometry(g).app;
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let label = self.label(g_handle(g));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::G(g)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        self.lines.list_head("MEMBER TAGS");
        for &m in &members {
            let parent = self.s.part_parent(m);
            let geometry = self.s.geometry(parent);
            if self.s.system_node(parent) || geometry.type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            if !scalable && self.s.g_nodes[parent].original_set.is_some_and(|set| set != g) {
                continue;
            }
            self.lines.list_int(self.g_tag(parent));
        }
        self.lines.list_end();
        self.write_common(g);
        self.lines.separator();
    }

    /// `DCM2_non_rigid_set::get_centre(&g)` of a scalable set in `write_scalable_set` (0x340c20) with the manager
    /// globals byte +146 set: `DCM2_frustum_wrapper::get_scaling_centre` (0x560ed0) gives 0 with no callback for a
    /// system node (slot 55), else it asks the application (`DCM_scaling_centre`). The code goes into +688, and the
    /// geometry of the code 2 into +672 (else null).
    ///
    /// # Panics
    ///
    /// For the code 2 with a geometry: the tag of the g node of the application pointer (`FSCALING_CENTRE TAG`) has
    /// no port (task B.7, part b).
    fn set_scaling_centre(&mut self, g: Id<GNode>) {
        if !self.asks() {
            // With the byte +146 clear, `centre_gnode` (+672) and the cached code (+688): no question.
            let cached = self.s.g_nodes[g]
                .app_set
                .as_deref()
                .is_some_and(|set| set.scaling_centre == 2 && !set.scaling_centre_geometry.is_null());
            if cached {
                not_ported("the FSCALING_CENTRE TAG of a scalable set with a cached scaling centre geometry");
            }
            return;
        }
        let (code, centre) = if self.s.system_node(g) {
            (0, dcm_types::AppPtr::NULL)
        } else {
            let (code, centre) = self.s.app.scaling_centre(self.s.geometry(g).app);
            (code.0, centre)
        };
        let geometry = if code == 2 { centre } else { dcm_types::AppPtr::NULL };
        if let Some(set) = self.s.g_nodes[g].app_set.as_deref_mut() {
            set.scaling_centre = code;
            set.scaling_centre_geometry = geometry;
        }
        if code == 2 && !geometry.is_null() {
            not_ported("the FSCALING_CENTRE TAG of a scalable set with a scaling centre geometry");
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
        // With the byte +172: `DCM2_frustum_wrapper::circle_allow_zero_radius` (0x55d2a0). The geometry has no PGM
        // pointer, thus the frustum slot 136 with the application pointer. With no query:
        // `DCM_ALLOW_ZERO_RADIUS_DEFAULT` (2).
        let zero = if self.asks() {
            self.s.app.circle_allow_zero_radius(self.app_of(g)).0
        } else {
            2
        };
        let text = text_or_stop(texts::DCM_allow_zero_radius(zero), "DCM_allow_zero_radius", zero);
        self.lines.entry_text("ALLOW_ZERO_RADIUS", text);
        // With the byte +172: `DCM2_frustum_wrapper::circle_allow_inversion` (0x55d780). With no query: the cached
        // answer if the geometry has one (`have_cached_allow_circle_inversion`, 0x5bb9b0: bit 1 of +372;
        // `cached_allow_circle_inversion`, 0x5bb9c0: 0 with bit 2, else 1 plus bit 3), else
        // `DCM_ALLOW_CIRCLE_INVERSION_DEFAULT` (3).
        let inversion = if self.asks() {
            self.s.app.circle_allow_inversion(self.app_of(g)).0
        } else {
            let flags = self.s.geometry(g).flags_372;
            match (flags & 2 != 0, flags & 4 != 0) {
                (false, _) => 3,
                (true, true) => 0,
                (true, false) => i32::from(flags & 8 != 0) + 1,
            }
        };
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

    /// The ellipse of `xmit_gnodes` (case 3, `write_ellipse`, 0x344ef0, then `write_g_node_common`): `CLASS ELLIPSE`
    /// with `FIS_PERIODIC 1`, the extensions (an ellipse of the port has none, thus `write_extensions` writes
    /// nothing), the centre, the direction, and the two radii (slots 55 thru 58 with `true`), then the
    /// `CLASS BOUNDED_ELLIPSE`.
    ///
    /// With the manager globals byte +146 set, a geometry of the application asks the frustum
    /// (`DCM2_geometry::ellipse_centre` and the others): `ellipse_center`, `ellipse_direction` (then
    /// `D3U_normalise`), `ellipse_major_radius`, and `ellipse_minor_radius`. In a state that is not 0, the frustum
    /// reads (0x43ebc0, 0x43eee0, 0x43f000) apply the rotation, the offset 1, and the offset 2 of the state. Else the
    /// cached values, and the cached direction after `D3U_normalise`.
    fn ellipse_node(&mut self, g: Id<GNode>) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS ELLIPSE", tag);
        self.lines.entry_int("FIS_PERIODIC", 1);
        let centre = self.ellipse_centre(g);
        let (direction, major, minor) = if self.reads_application(g) {
            let app = self.s.geometry(g).app;
            let [x, y] = self.s.app.ellipse_direction(app);
            let mut direction = Vec2::new(x, y);
            let mut major = self.s.app.ellipse_major_radius(app);
            let mut minor = self.s.app.ellipse_minor_radius(app);
            let view = self.view(g);
            if view.state.0 != 0 {
                let geometry = self.s.bond_geometry(g);
                direction = geometry.apply_rotation_to(direction, &view);
                major = geometry.apply_offset_1_to(major, &view);
                minor = geometry.apply_offset_2_to(minor, &view);
            }
            (direction.normalised(), major, minor)
        } else if !self.reads_cache(g) {
            let (geometry, view) = self.present(g);
            (
                geometry.ellipse_direction(&view, true, true),
                geometry.ellipse_major_radius(&view, true),
                geometry.ellipse_minor_radius(&view, true),
            )
        } else {
            match self.cached(g) {
                crate::model::geometry::GeometryValue::Ellipse {
                    direction,
                    major_radius,
                    minor_radius,
                    ..
                } => (direction.normalised(), major_radius, minor_radius),
                _ => not_ported("the values of an ellipse with no cached ellipse"),
            }
        };
        self.lines.entry_vector("FCENTRE", [centre.x, centre.y]);
        self.lines.entry_vector("FDIRECTION", [direction.x, direction.y]);
        self.lines.entry_double("FMAJOR_RADIUS", major);
        self.lines.entry_double("FMINOR_RADIUS", minor);
        self.lines.separator();
        self.set_tag(Tagged::G(g), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS BOUNDED_ELLIPSE", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FELLIPSE TAG", self.tag - 2);
        self.write_common(g);
        self.lines.separator();
    }

    /// `ellipse_centre(true)` (slot 55, 0x43ea70) of an ellipse: with the manager globals byte +146 set, a geometry of
    /// the application asks `ellipse_center`, else the cached centre. The transform of a state that is not 0 applies.
    fn ellipse_centre(&self, g: Id<GNode>) -> Vec2 {
        if self.reads_application(g) {
            let [x, y] = self.s.app.ellipse_center(self.s.geometry(g).app);
            return self.transformed_application_point(g, Vec2::new(x, y));
        }
        if !self.reads_cache(g) {
            let (geometry, view) = self.present(g);
            return geometry.ellipse_centre(&view, true);
        }
        match self.cached(g) {
            crate::model::geometry::GeometryValue::Ellipse { centre, .. } => centre,
            _ => not_ported("the centre of an ellipse with no cached ellipse"),
        }
    }

    /// `write_offsets_and_copies(g, &geometry_tag, &node_tag)` (0x345d90) of a curve (the types 3 thru 6) that is not
    /// a copy parametric: `write_parametric_offset(node, 0.0, geometry_tag, node_tag, 0, ellipse)` of `g` and of each
    /// split child (`DCM2_g_node::child`), then `write_copy_parametrics` (0x345d40) if the node has copies. `tags` are
    /// the tags of the two blocks of the curve, and `ellipse` is `true` for the type 3. A node with no offset (+192)
    /// and no copy writes nothing.
    ///
    /// `write_copy_parametrics` (the part 0x345c50) walks the g nodes of `DCM2_g_node::get_g` (0x287e10) of the node and
    /// gives each copy node (slot 304) whose original (slot 303) is the node to [`Self::copy_parametric`].
    ///
    /// # Panics
    ///
    /// For more than one copy: the order of the walk of `get_g` (slot 156) is not measured (task B.7, part b).
    fn offsets_and_copies(&mut self, g: Id<GNode>, tags: (i32, i32)) {
        let ellipse = self.s.geometry(g).kind == GeometryKind::ELLIPSE;
        let children = self.s.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for node in std::iter::once(g).chain(children) {
            self.parametric_offsets(node, 0.0, tags, 0, ellipse);
        }
        let copies = self.s.g_nodes[g].copies.clone();
        if copies.len() > 1 {
            not_ported("the order of more copies of a curve in write_copy_parametrics (0x345d40, get_g 0x287e10)");
        }
        for copy in copies {
            self.copy_parametric(copy, tags);
        }
    }

    /// `write_copy_parametric(copy, parent_tag, parent_node_tag, &position)` (0x3457b0):
    ///
    /// 1. `CLASS COPY_PARAMETRIC_GEOMETRY` with the next tag, and `FPARENT TAG` the tag of the geometry block of the
    ///    original.
    /// 2. `FTRANSFORM`: slot 125 of the copy (`copy_transform(T, true)`), then `DCM2_transform_2d::output(m, L, A, E,
    ///    Lg)` with Lg the linear accuracy of the g2 globals of the copy (+88), and the list of m00, m01, m02, m12, and
    ///    1.0. Then the separator.
    /// 3. The copy node gets the next tag in the tag list (if it has none), then `CLASS COPY_PARAMETRIC` with that tag,
    ///    `write_bgeom` with the next position, `FPARAMETRIC TAG` (the tag of step 1), `FPARENT TAG` (the tag of the
    ///    node block of the original), the integer, the partition, the handle, and the separator.
    /// 4. `write_parametric_offset(copy, 0.0, tag − 2, tag − 1, 0, false)`.
    fn copy_parametric(&mut self, copy: Id<GNode>, (parent_tag, parent_node_tag): (i32, i32)) {
        let geometry_tag = self.next_tag();
        self.lines.entry_int("CLASS COPY_PARAMETRIC_GEOMETRY", geometry_tag);
        self.lines.entry_int("FPARENT TAG", parent_tag);
        let partition = self.s.partition_of(copy);
        let view = self.view(copy);
        let (_, transform) = self.s.bond_geometry(copy).copy_transform(&view, true);
        let accuracy = self.s.partition_g2(partition).linear_accuracy;
        let (m, ..) = transform.output(self.s.globals.resolutions.relative, accuracy);
        self.lines.list_head("FTRANSFORM");
        for value in [m[0][0], m[0][1], m[0][2], m[1][2], 1.0] {
            self.lines.list_double(value);
        }
        self.lines.list_end();
        self.lines.separator();
        self.set_tag(Tagged::G(copy), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS COPY_PARAMETRIC", tag);
        let position = self.next_position();
        self.write_bgeom(copy, position);
        self.lines.entry_int("FPARAMETRIC TAG", geometry_tag);
        self.lines.entry_int("FPARENT TAG", parent_node_tag);
        self.write_common(copy);
        self.lines.separator();
        self.parametric_offsets(copy, 0.0, (self.tag - 2, self.tag - 1), 0, false);
    }

    /// `write_parametric_offset(g, parent_distance, parent_tag, parent_node_tag, depth, ellipse, &position)`
    /// (0x345340): for each offset node of `g` (the list +192), the separator, the `CLASS OFFSET_G_ELL` (an offset of
    /// an ellipse at the depth 0) or `CLASS OFFSET_G_PARA` block with `FROM ELLIPSE`, `FIS_PERIODIC` (slot 66 of the
    /// geometry of `g`), the extensions (none in the port), the parent tag, the distance |d − parent distance| and the
    /// side (`DCM2_get_offset_side`), the separator, the `CLASS OFFSET_P_ELL` or `CLASS OFFSET_P_PARA` block of the
    /// node, its copies (none in the port), then the offsets of the offset node at the depth + 1. O(n) in the offset
    /// tree.
    ///
    /// d is slot 129 of the offset geometry (`offset_distance(true)`, 0x5d7940) with the manager globals byte +146
    /// set: [`Self::frustum_offset_distance`].
    ///
    /// # Panics
    ///
    /// For an offset of a curve that is not an ellipse or an offset of an ellipse (the port makes no other offset).
    fn parametric_offsets(&mut self, g: Id<GNode>, parent_distance: f64, tags: (i32, i32), depth: i32, ellipse: bool) {
        let offsets = self.s.g_nodes[g].offsets.clone();
        if offsets.is_empty() {
            return;
        }
        let periodic = match self.s.geometry(g).kind {
            GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => true,
            kind => not_ported(&format!(
                "write_parametric_offset (0x345340) of an offset of the geometry type {}",
                kind.0
            )),
        };
        for offset in offsets {
            self.lines.separator();
            let geometry_tag = self.tag;
            let d = if self.asks() {
                self.frustum_offset_distance(self.s.g_nodes[offset].geometry)
            } else {
                // With the byte +146 clear, slot 129 is the distance +416, plus the offset 1 of a state that is not 0.
                let view = self.view(offset);
                let distance = self.s.offset_geometry(offset).distance;
                if view.state.0 == 0 {
                    distance
                } else {
                    self.s.bond_geometry(offset).apply_offset_1_to(distance, &view)
                }
            };
            let kind = self.s.geometry(offset).kind;
            let tol = self.s.globals.resolutions.linear;
            let side = crate::system::offset::offset_side(kind, tol, d - parent_distance);
            let ellipse_class = depth == 0 && kind == GeometryKind::OFFSET_ELLIPSE;
            let tag = self.next_tag();
            self.lines.entry_int(
                if ellipse_class {
                    "CLASS OFFSET_G_ELL"
                } else {
                    "CLASS OFFSET_G_PARA"
                },
                tag,
            );
            self.lines.entry_int("FROM ELLIPSE", i32::from(ellipse));
            self.lines.entry_int("FIS_PERIODIC", i32::from(periodic));
            self.lines.entry_int("OFFPARENT TAG", tags.0);
            self.lines.entry_double("OFFSET", (d - parent_distance).abs());
            self.lines.entry_int("SIDE", side);
            self.set_tag(Tagged::G(offset), self.tag);
            self.lines.separator();
            let node_tag = self.next_tag();
            self.lines.entry_int(
                if ellipse_class {
                    "CLASS OFFSET_P_ELL"
                } else {
                    "CLASS OFFSET_P_PARA"
                },
                node_tag,
            );
            let position = self.next_position();
            self.write_bgeom(offset, position);
            self.lines.entry_int("FPARAMETRIC TAG", self.tag - 2);
            self.lines.entry_int("OFFPARENT TAG", tags.1);
            self.write_common(offset);
            self.lines.separator();
            self.parametric_offsets(offset, d, (geometry_tag, node_tag), depth + 1, ellipse);
        }
    }

    /// Slot 129 (`offset_distance(true)`, 0x5d7940) of the offset geometry `id` with the manager globals byte +146
    /// set, in the state 0: d = the answer of `offset_distance(offset, parent)`, negated if the answer of
    /// `offset_orientation(offset, parent)` is 0 or 2, plus slot 129 of the parent (0.0 for a curve that is not an
    /// offset). O(k) in the depth of the offset tree.
    ///
    /// # Panics
    ///
    /// For an internal offset geometry (task B.7, part b).
    fn frustum_offset_distance(&self, id: Id<crate::system::nodes::Geometry>) -> f64 {
        let geometry = &self.s.geometries[id];
        let Some(offset) = geometry.offset.as_ref() else {
            return 0.0;
        };
        if geometry.internal {
            not_ported("the offset distance of an internal offset geometry in write_parametric_offset (0x345340)");
        }
        let (app, parent) = (geometry.app, offset.parent);
        let parent_app = self.s.geometries[parent].app;
        let d = self.s.app.offset_distance(app, parent_app);
        let side = self.s.app.offset_orientation(app, parent_app).0;
        let d = if side & !2 == 0 { -d } else { d };
        self.frustum_offset_distance(parent) + d
    }

    /// The pattern data of the geometry of a linear or a circular pattern node.
    fn pattern_data(&self, g: Id<GNode>) -> crate::system::patterns::PatternGeometry {
        self.s
            .geometry(g)
            .pattern
            .unwrap_or_else(|| not_ported("a pattern node with no pattern geometry"))
    }

    /// The `CLASS PATTERN_NODE` block of a pattern node, after the block of its geometry: the tag of the node, the
    /// common lines of `write_bgeom`, the tag of the geometry block, the tag of the part parent of the reference
    /// (`pattern_reference`, +528, then slot 316), and the lines of `write_g_node_common`.
    fn pattern_node_block(&mut self, g: Id<GNode>, reference: Id<GNode>) {
        self.set_tag(Tagged::G(g), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS PATTERN_NODE", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FPATTERN TAG", self.tag - 2);
        self.lines.entry_int("FPATREF TAG", self.g_tag(reference));
        self.write_common(g);
        self.lines.separator();
    }

    /// The reference of a pattern node (`pattern_reference`, slot 369, +528).
    fn pattern_reference_of(&self, g: Id<GNode>) -> Id<GNode> {
        self.s.g_nodes[g]
            .pattern
            .as_ref()
            .map(|data| data.reference)
            .unwrap_or_else(|| not_ported("a pattern node with no reference"))
    }

    /// The linear pattern of `xmit_gnodes` (case 16): `CLASS LINEAR_PATTERN` with the position of the reference
    /// (slot 169 of its geometry, `value(true)`), the value (slot 86, `pattern_value(true)`), the flag
    /// `app_supplies_value` (+400), and the direction (slot 94, `pattern_direction(true, true)`). The pattern
    /// geometry has no frustum read: in the state 0 the value and the axis are the cached fields, and the direction
    /// is the axis after `D3U_normalise`.
    fn linear_pattern_node(&mut self, g: Id<GNode>) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS LINEAR_PATTERN", tag);
        let reference = self.pattern_reference_of(g);
        let position = self.position_of(reference);
        self.lines.entry_vector("FPOSITION", [position.x, position.y]);
        let data = self.pattern_data(g);
        let (value, direction) = if self.reads_cache(g) {
            (data.value, data.axis.normalised())
        } else {
            let (geometry, view) = self.present(g);
            (
                geometry.pattern_value(&view),
                geometry.pattern_direction(&view, true, true),
            )
        };
        self.lines.entry_double("FVALUE", value);
        self.lines
            .entry_int("FUSER_SUPPLIED_VALUE", i32::from(data.app_supplies));
        self.lines.entry_vector("FDIRECTION", [direction.x, direction.y]);
        self.lines.separator();
        self.pattern_node_block(g, reference);
    }

    /// The circular pattern of `xmit_gnodes` (case 17): `CLASS CIRCULAR_PATTERN` with the centre (slot 95,
    /// `pattern_centre(true)`, the axis +408 in the state 0), the value (slot 86), the flag `app_supplies_value` of
    /// slot 99 (`circular_pattern`, the geometry itself), and the centre again as `FCENTRE`.
    fn circular_pattern_node(&mut self, g: Id<GNode>) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS CIRCULAR_PATTERN", tag);
        let data = self.pattern_data(g);
        let (centre, value) = if self.reads_cache(g) {
            (data.axis, data.value)
        } else {
            let (geometry, view) = self.present(g);
            (geometry.value(&view), geometry.pattern_value(&view))
        };
        self.lines.entry_vector("FPOSITION", [centre.x, centre.y]);
        self.lines.entry_double("FVALUE", value);
        self.lines
            .entry_int("FUSER_SUPPLIED_VALUE", i32::from(data.app_supplies));
        self.lines.entry_vector("FCENTRE", [centre.x, centre.y]);
        self.lines.separator();
        let reference = self.pattern_reference_of(g);
        self.pattern_node_block(g, reference);
    }

    /// The 2D pattern of `xmit_gnodes` (case 25): `CLASS PATT2D` with the two values (slot 87, `patt2d_values(true)`,
    /// the cached values in the state 0), the flag `app_supplies_value` (+408), and the directions of the two
    /// references (slot 172, `direction(true, true)`, of the geometries of +528 and +536). Then the
    /// `CLASS PATT2D_NODE` with the tags of the two references and of the geometry block.
    fn pattern_2d_node(&mut self, g: Id<GNode>) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS PATT2D", tag);
        let data = self
            .s
            .geometry(g)
            .pattern_2d
            .unwrap_or_else(|| not_ported("a 2D pattern node with no 2D pattern geometry"));
        let values = if self.reads_cache(g) {
            data.values
        } else {
            let (geometry, view) = self.present(g);
            geometry.patt2d_values(&view, true)
        };
        self.lines.entry_double("FVAL1", values[0]);
        self.lines.entry_double("FVAL2", values[1]);
        self.lines
            .entry_int("FUSER_SUPPLIED_VALUE", i32::from(data.app_supplies));
        let references = self.s.g_nodes[g]
            .pattern_2d
            .as_ref()
            .map(|node| node.references)
            .unwrap_or_else(|| not_ported("a 2D pattern node with no references"));
        let first = self.direction_of(references[0]);
        let second = self.direction_of(references[1]);
        self.lines.entry_vector("FDIR1", [first.x, first.y]);
        self.lines.entry_vector("FDIR2", [second.x, second.y]);
        self.lines.separator();
        self.set_tag(Tagged::G(g), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS PATT2D_NODE", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FREF1 TAG", self.g_tag(references[0]));
        self.lines.entry_int("FREF2 TAG", self.g_tag(references[1]));
        self.lines.entry_int("FPATT2D TAG", self.tag - 2);
        self.write_common(g);
        self.lines.separator();
    }

    /// `direction(true, true)` (slot 172) of the geometry of `g`: a line gives `line_direction(true, true)`, a linear
    /// pattern its axis after `D3U_normalise`.
    fn direction_of(&self, g: Id<GNode>) -> Vec2 {
        match self.s.geometry(g).kind {
            GeometryKind::LINE => self.line_direction(g),
            GeometryKind::LINEAR_PATTERN if !self.reads_cache(g) => {
                let (geometry, view) = self.present(g);
                geometry.pattern_direction(&view, true, true)
            }
            GeometryKind::LINEAR_PATTERN => self.pattern_data(g).axis.normalised(),
            kind => not_ported(&format!("the direction (slot 172) of the geometry type {}", kind.0)),
        }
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
        // With the byte +146 clear, `DCM2_scalar_freedom::value(true)` in the state of the partition.
        let value = if self.reads_application(v) {
            self.s.app.variable_start_value(app)
        } else {
            let state = self.state_of(self.s.partition_of(v));
            self.s.public_variable(v).value_in(state)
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

    /// `write_entry("STATUS", g, status)` (0x339cc0): the public status and the internal status of the state of the
    /// partition of `g`. The public status `G_UNDER_DEFINED` adds the line of its bits.
    fn write_g_status(&mut self, g: Id<GNode>) {
        let slot = self.status_slot_of(self.s.partition_of(g));
        let node = &self.s.g_nodes[g];
        let (status, internal, underdefined) = (node.status, node.s_status[slot], node.underdefined);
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

    /// `write_entry("STATUS", p, status)` (0x33a2d0, the overload of a `DCM2_p_node`) of the p node of a help point
    /// (`xmit_help_point`, 0x33a550): the public status of the p node (+256) with the long text of
    /// `DCM2_enum_to_string(g_node_status)` (0x652020, for example `G_FIXED`) and its internal status of the state of
    /// its partition with the short text. The statuses 6 to 8 with option 10060 at 0 give `STATUS G_NOT_CONSISTENT (`
    /// and the internal status, then ` )` and a line end with no space. This overload writes no under-defined bits.
    ///
    /// The statuses 6 to 8 with option 10060 not 0 give no line: the jump at 0x33a409 goes to the flush of the end
    /// (0x33a3b8). The overload of a g node (0x339cc0) writes the long form there.
    fn write_p_status(&mut self, p: Id<PNode>) {
        let slot = self.status_slot_of(self.s.partition_of_p(p));
        let node = &self.s.p_nodes.nodes[p];
        let (status, internal) = (node.status, node.s_status[slot]);
        let form = p_status_form(status, self.status_version());
        if form == PStatusForm::NoLine {
            self.lines.entry_with_end("", "");
            return;
        }
        let internal_text = text_or_stop(node_status_text(internal), "DCM2_node_status", internal);
        if form == PStatusForm::NotConsistent {
            self.lines
                .entry_with_end(&format!("STATUS G_NOT_CONSISTENT ({internal_text}"), " )\n");
        } else {
            let public = text_or_stop(texts::g_node_status(status), "g_node_status", status);
            self.lines.entry(&format!("STATUS {public} ({internal_text})"));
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
        let asks = self.asks()
            && !self.s.system_node(g)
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
    ///
    /// The globals are the g2 globals of the main partition (`debug_xmit_ostream`, 0x694160: main partition +2400,
    /// then +256). A `DCM2_apply_transforms(globals, flag, 0)` (0x5a6a40) gives them the state 0 during the walk if
    /// the flag is set: option 1038200 is off and the manager globals byte +32 is 0 (always in the port). The
    /// destructor gives the state back. The active g2 globals of the port go back to their partition at the end.
    pub(super) fn d_nodes(&mut self, nodes: &[Id<DNode>]) {
        let owner = self.s.g2_owner;
        let main = self.s.main;
        self.s.use_g2(main);
        let saved = self.s.globals.apply_state;
        if !self.s.globals.options.flag(crate::options::keys::VTK_FRUSTUM_MODE) {
            self.s.globals.apply_state = ApplyState(0);
        }
        self.d_nodes_walk(nodes);
        self.s.globals.apply_state = saved;
        if self.s.partitions.get(owner).is_some() {
            self.s.use_g2(owner);
        }
    }

    /// The walk of [`Self::d_nodes`] in the state of the g2 globals of the main partition.
    ///
    /// An EQUAL_PARAMETER (17) of a partition with no t node (`use_t_nodes`, 0x638b10) has no place in the first
    /// walk. A second walk writes these d nodes after the others (the decompiled lines 571 thru 600):
    /// `write_constraint` with the next position, the integer of the node before the write, the integers of its two
    /// bonds, the partition, and the separator.
    fn d_nodes_walk(&mut self, nodes: &[Id<DNode>]) {
        let equal_parameter =
            |s: &System<F>, d: Id<DNode>| s.d_nodes[d].kind.0 == 17 && !s.use_t_nodes(s.partition_of_d(d));
        // The tag of the last expression (`v71`): 0 at the start, and each dimension of the walk writes its own.
        let mut expression = 0;
        for &d in nodes {
            if equal_parameter(self.s, d) {
                continue;
            }
            let node = &self.s.d_nodes[d];
            if node.kind.0 == 17 {
                not_ported("an EQUAL_PARAMETER d node of a partition with t nodes in xmit_dnodes (0x33dda0)");
            }
            let g1 = self.s.initial_g_node(node.bonds[0]);
            let g2 = self.s.initial_g_node(node.bonds[1]);
            let number = node.number;
            if [g1, g2].iter().any(|&g| self.s.geometry(g).kind.0 == 13) {
                // A d node of a variable (decompiled line 563): `write_dimension` with no help point arrays and the
                // tag of the last expression, with no read of the ends.
                self.write_dimension(d, number, expression, &HelpPointTags::default());
                continue;
            }
            let p_nodes = node.bonds.map(|h| self.end_p_node(h));
            let dimension = crate::numeric::cache::a_dimension(node.kind);
            // The two ends (decompiled lines 297 thru 494): the end 1 (g1, the dimension end +32) and the end 2 (g2,
            // the end +40). Refer to `end_vector`.
            let mut tags = HelpPointTags::default();
            let first = self.end_vector(d, 0, [g1, g2], dimension, p_nodes[0], &mut tags);
            let second = self.end_vector(d, 1, [g2, g1], dimension, p_nodes[1], &mut tags);
            if dimension {
                // The expression of the variable, and the `CLASS POINT` at the middle of the two points.
                expression = self.write_expression(self.s.dimension_variables.get(&d).copied());
                let tag = self.next_tag();
                self.lines.entry_int("CLASS POINT", tag);
                let middle = (first + second) * 0.5;
                self.lines.entry_vector("FVALUE", [middle.x, middle.y]);
                self.lines.separator();
            }
            self.write_dimension(d, number, expression, &tags);
        }
        for &d in nodes {
            if !equal_parameter(self.s, d) {
                continue;
            }
            let number = self.s.d_nodes[d].number;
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
    }

    /// The p node of the bond `h` for `xmit_dnodes` (0x33dda0, the decompiled lines 178 thru 296): the p node of the h
    /// node (+88) counts if its flag 8 (+184) is set, because slots 1440 and 1448 (`eq_para_pn1`, `eq_para_pn2`) of
    /// a d node that is not an EQUAL_PARAMETER give null. `TMP FIXED` is then 1 if the p node is fixed (+248 is 0).
    /// The port has no p node in the place of a g node of the d node (slot 2232) and no node at +80 of an h node,
    /// thus the other branches of the original do not occur. O(1).
    fn end_p_node(&self, h: Id<crate::system::nodes::Bond>) -> Option<EndPNode> {
        let &p = self.s.p_nodes.by_bond.get(&h)?;
        let node = &self.s.p_nodes.nodes[p];
        (node.flags & ASKED != 0).then_some(EndPNode {
            p,
            fixed: node.fixed == FixedState::FIXED,
        })
    }

    /// The vector of the end `k` of the d node `d` in `xmit_dnodes` (0x33dda0): `ends` is the g node of the end (g1
    /// for the end 0, the dimension end +32, and g2 for the end 1, the end +40) and the g node of the other end. The
    /// cases in the sequence of the original:
    ///
    /// 1. An angle (`effective_type` 1) whose g node of the end is a curve (the type bits 0xD0070): slot 169 of its
    ///    geometry (`value(true)`).
    /// 2. An end with a help point: [`Self::help_end`].
    /// 3. A curve at the other end: slot 169 of the geometry of the end if it is also a curve, else slot 169 of the
    ///    other geometry, projected onto the geometry of the end (`DCM2_gm_projected_point`).
    /// 4. An ellipse at the other end with an offset node at the end, and an offset node at the other end: these
    ///    stop (task B.7, part b).
    /// 5. A dimension: the near point on the geometry of the end ([`Self::near_point`] of the other geometry and the
    ///    geometry of the end). Each other d node gives (0, 0) with no read.
    ///
    /// # Panics
    ///
    /// For the stops of the cases 4 and 5 and of the functions that they call.
    fn end_vector(
        &mut self,
        d: Id<DNode>,
        k: usize,
        [end, other]: [Id<GNode>; 2],
        dimension: bool,
        p_node: Option<EndPNode>,
        tags: &mut HelpPointTags,
    ) -> Vec2 {
        let curve = |g: Id<GNode>| self.s.geometry(g).type_bit & CURVE_TYPES != 0;
        let (end_curve, other_curve) = (curve(end), curve(other));
        let kind = crate::measure::residual::effective_type(self.s.d_nodes[d].data.kind);
        if kind == crate::model::kinds::ConstraintKind::ANGLE && end_curve {
            return self.curve_value(end);
        }
        if let Some(vector) = self.help_end(d, k, end, p_node, tags) {
            return vector;
        }
        if other_curve {
            if end_curve {
                return self.curve_value(end);
            }
            let p = self.curve_value(other);
            return self.projected_point(p, end);
        }
        // `offset_node` (node data slot 12) and `an_alias_parametric` of each end.
        let offset_alias = |g: Id<GNode>| self.s.g_nodes[g].offset_parent.is_some() && self.s.an_alias_parametric(g);
        if self.s.geometry(other).kind == GeometryKind::ELLIPSE && offset_alias(end) {
            return self.curve_value(end);
        }
        if offset_alias(other) {
            if self.s.an_alias_parametric(end) {
                return self.curve_value(end);
            }
            let p = self.curve_value(other);
            return self.projected_point(p, end);
        }
        if dimension {
            self.near_point_checks(end, other);
            return self.near_point(other, end).0;
        }
        Vec2::ZERO
    }

    /// Slot 169 (`value(true)`) of the geometry of `g` in `xmit_dnodes`: the position of a point, a line, a circle, or
    /// an ellipse with the reads of the writer ([`Self::position_of`]), the start of a spline (`DCM2_spline::value`,
    /// 0x5dd270), or the point at 0.5 of a conic (`DCM2_conic::value`, 0x306080). The curves have no frustum read.
    ///
    /// # Panics
    ///
    /// For the other types: a parametric curve asks the application (task B.7, part b).
    fn curve_value(&self, g: Id<GNode>) -> Vec2 {
        match self.s.geometry(g).kind {
            GeometryKind::SPLINE | GeometryKind::CONIC => {
                let view = if self.asks() {
                    crate::construct::geometry::ViewContext {
                        state: self.view(g).state,
                        ..self.s.bond_globals().view
                    }
                } else {
                    self.view(g)
                };
                self.s.bond_geometry(g).value(&view)
            }
            GeometryKind::OFFSET_ELLIPSE if !self.asks() => {
                // `DCM2_orig_offset_curve::value` (0x5d7a80) with no query: slot 169 of the base curve (+392), the
                // centre of the ellipse with the reads of the writer. The base is the first parent that is not an
                // offset curve (`offset_base`, slot 114).
                let mut base = g;
                while let Some(parent) = self.s.g_nodes[base].offset_parent {
                    base = parent;
                }
                let is_base = self.s.g_nodes[base].geometry == self.s.offset_geometry(g).base;
                if !is_base || self.s.geometry(base).kind != GeometryKind::ELLIPSE {
                    not_ported(
                        "slot 169 of an offset curve whose base is not an ellipse g node in xmit_dnodes (0x33dda0)",
                    );
                }
                self.ellipse_centre(base)
            }
            GeometryKind::PARAMETRIC if !self.asks() => {
                // `DCM2_parametric::value(true)` (0x76d280) with no query: slot 66 gives the stored minimum (or the
                // parameter of an active extension at the minimum end), then P of slot 61 at it (P only, the side 2)
                // in the present state.
                let Some(curve) = self.s.geometry(g).parametric.as_deref() else {
                    not_ported("slot 169 of a copy parametric with no query in xmit_dnodes (0x33dda0)");
                };
                let b = curve.limits().lo;
                let view = crate::construct::geometry::ViewContext {
                    state: self.view(g).state,
                    ..self.s.bond_globals().view
                };
                self.s
                    .bond_geometry(g)
                    .parametric_app_evaluator(
                        &view,
                        b,
                        true,
                        crate::construct::spline_root::PN_DEFAULT,
                        crate::construct::parametric::POINT_ONLY,
                    )
                    .point
            }
            GeometryKind::OFFSET_ELLIPSE => {
                // `DCM2_orig_offset_curve::value` (0x5d7a80): slot 169 of the base curve (+392), the centre of an
                // ellipse (`ellipse_centre(true)`, which asks the application).
                let base = &self.s.geometries[self.s.offset_geometry(g).base];
                match base.kind {
                    GeometryKind::ELLIPSE if !base.internal && base.app != dcm_types::AppPtr::NULL => {
                        let [x, y] = self.s.app.ellipse_center(base.app);
                        Vec2::new(x, y)
                    }
                    _ => not_ported("slot 169 of an offset of an internal ellipse in xmit_dnodes (0x33dda0)"),
                }
            }
            GeometryKind::PARAMETRIC if self.reads_application(g) => {
                // `DCM2_parametric::value(true)` (0x76d280): slot 66 (`parametric_limits(&a, &b)`) asks
                // `parametric_limits`, then P of slot 61 at b (P only, the side 2).
                let Some([_, b]) = self.s.app.parametric_limits(self.s.geometry(g).app) else {
                    not_ported("slot 169 of a periodic parametric curve in xmit_dnodes (0x33dda0)");
                };
                let view = self.s.bond_globals().view;
                self.s
                    .bond_geometry(g)
                    .parametric_app_evaluator(
                        &view,
                        b,
                        true,
                        crate::construct::spline_root::PN_DEFAULT,
                        crate::construct::parametric::POINT_ONLY,
                    )
                    .point
            }
            GeometryKind::POINT
            | GeometryKind::LINE
            | GeometryKind::CIRCLE
            | GeometryKind::FIXED_RADIUS_CIRCLE
            | GeometryKind::ELLIPSE => self.position_of(g),
            kind => not_ported(&format!(
                "slot 169 of the geometry type {} in xmit_dnodes (0x33dda0)",
                kind.0
            )),
        }
    }

    /// The end `k` (0 for the end +32 of g1, 1 for the end +40 of g2) of the d node `d` with a help point on the g
    /// node `g`: the vector of the help point (`DCM2_dimension_data::dimension_vector`, 0x3847b0, slot 3 of the help
    /// object with `true`), then `xmit_help_point(data, g, ...)` (0x33a550) with no p node and no t node. `None` for
    /// an end with no help point.
    ///
    /// The vector of a help vector is its vector. The vector of a help parameter is the point of the curve at the
    /// parameter (`DCM2_help_parameter::vector`, 0x61c2d0). `xmit_help_point` writes the `CLASS POINT` of the vector
    /// and the `CLASS HELP_POINT_DATA` with `IS PNODE 0`, `TMP FIXED 0`, the tag of the point, and the next picking
    /// tag. The tags of the two classes go into `tags`. A curve (the type bits 0xD0070) adds the parameter
    /// (`DCM2_dim_end::parameter_value`, 0x389830) and the tag of its geometry block (`FPARAMETRIC TAG`).
    ///
    /// # Panics
    ///
    /// For a state of the g2 globals that is not 0 (a transform slot), for a help parameter on a geometry that is not
    /// a spline or a conic, and for an alias parametric that is not a curve (the types 20 and 21: `enquire_help_point`
    /// and slot 10 of the help object).
    fn help_end(
        &mut self,
        d: Id<DNode>,
        k: usize,
        g: Id<GNode>,
        p_node: Option<EndPNode>,
        tags: &mut HelpPointTags,
    ) -> Option<Vec2> {
        let data = &self.s.d_nodes[d].data;
        if !data.help_points[k] {
            return None;
        }
        let (vectors, parameters) = (data.vectors[k], data.parameters[k]);
        if vectors.is_none() && parameters.is_none() {
            return None;
        }
        // The help objects read the g2 globals of the partition of the d node: the main partition has the state of
        // `d_nodes`, and each other partition keeps its own state.
        let state = self.state_of(self.s.partition_of(g));
        let (vector, parameter) = match (vectors, parameters) {
            (Some(end), _) => (end.help.vector(state, true), None),
            (None, Some(end)) => (
                self.help_parameter_point(g, &end.help),
                Some(end.help.parameter(state, true)),
            ),
            (None, None) => return None,
        };
        // `enquire_help_point` and slot 10 of the help object (`am_i_a_parameter`) of an alias parametric (`alias()`
        // is 3: the ellipses and the types 18 thru 21).
        let curve =
            self.s.geometry(g).type_bit & CURVE_TYPES != 0 || (self.s.an_alias_parametric(g) && parameter.is_some());
        let point = self.next_tag();
        tags.points[k] = point;
        self.lines.entry_int("CLASS POINT", point);
        self.lines.entry_vector("FVALUE", [vector.x, vector.y]);
        self.lines.separator();
        let help = self.next_tag();
        tags.data[k] = help;
        self.lines.entry_int("CLASS HELP_POINT_DATA", help);
        if let Some(end) = p_node {
            // The p node gets the tag of the help point data in the tag list, if it has no tag (0x33a640 thru
            // 0x33a6b0), then its status, `IS PNODE 1`, and its text label.
            self.set_tag(Tagged::P(end.p), help);
            self.write_p_status(end.p);
            self.lines.entry_int("IS PNODE", 1);
            if let Some(bytes) = self.s.p_labels.get(&end.p) {
                let text = String::from_utf8_lossy(bytes).replace(' ', "@");
                self.lines.entry_text("TEXT_LABEL", &text);
            }
        } else {
            self.lines.entry_int("IS PNODE", 0);
        }
        self.lines
            .entry_int("TMP FIXED", i32::from(p_node.is_some_and(|end| end.fixed)));
        self.lines.entry_int("FPOINT TAG", point);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        if curve {
            let parameter = parameter
                .unwrap_or_else(|| not_ported("the parameter of a help vector on a curve (xmit_help_point, 0x33a550)"));
            self.lines.entry_double("FPARAMETER", parameter);
            self.lines.entry_int("FPARAMETRIC TAG", self.parametric_tag(g));
        }
        self.lines.separator();
        Some(vector)
    }

    /// `DCM2_help_parameter::vector(true)` (slot 3, 0x61c2d0) of the help parameter `help` on `g` with the reads of
    /// the writer: the point of the curve at the parameter of `vector` (slot 61, the side 2).
    ///
    /// - A spline or a conic: their evaluators read no frustum ([`crate::construct::spline_root::help_parameter_point`]).
    /// - An ellipse (`DCM2_ellipse::parametric_evaluator`, 0x443870): with the manager globals byte +146 set, a
    ///   geometry of the application asks `ellipse_direction` (then `D3U_normalise`), `ellipse_major_radius`,
    ///   `ellipse_minor_radius`, and `ellipse_center`, in this sequence. With d, a, b, and c of these answers,
    ///   A = a·d (or (0, 0) if a < ε) and B = (−b)·(d.y, −d.x) (or (0, 0) if b < ε), and P = (c + A·cos t) + B·sin t.
    /// - An offset of an ellipse: with the query, the frustum evaluator of the base ellipse and the frustum offset
    ///   distance, then `build_offset_data`. Else the evaluator of the cached base ellipse and the cached distance.
    ///
    /// # Panics
    ///
    /// For the other types (task B.7, part b).
    fn help_parameter_point(&self, g: Id<GNode>, help: &crate::model::help_parameter::HelpParameter) -> Vec2 {
        let view = if self.asks() {
            crate::construct::geometry::ViewContext {
                state: self.view(g).state,
                ..self.s.bond_globals().view
            }
        } else {
            self.view(g)
        };
        let kind = self.s.geometry(g).kind;
        let frustum = matches!(kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE) && self.reads_application(g);
        if frustum && view.state.0 != 0 {
            not_ported(
                "the frustum evaluator of a help parameter in a partition with a state that is not 0 in the query \
                 (xmit_help_point, 0x33a550)",
            );
        }
        match kind {
            GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC => {
                let geometry = self.s.bond_geometry(g);
                crate::construct::spline_root::help_parameter_point(&geometry, help, &view)
            }
            GeometryKind::ELLIPSE if self.reads_application(g) => {
                let t = help.vector_parameter(view.state, true);
                self.frustum_ellipse_evaluator(self.s.geometry(g).app, t, view.epsilon)
                    .point
            }
            GeometryKind::OFFSET_ELLIPSE if self.reads_application(g) => {
                // `DCM2_offset_curve::parametric_evaluator` (0x5d8b60): the distance (slot 129), then the evaluator
                // of the base ellipse, then `build_offset_data`.
                let t = help.vector_parameter(view.state, true);
                let d = self.frustum_offset_distance(self.s.g_nodes[g].geometry);
                let base = &self.s.geometries[self.s.offset_geometry(g).base];
                if base.kind != GeometryKind::ELLIPSE || base.internal || base.app == dcm_types::AppPtr::NULL {
                    not_ported("the help parameter of an offset of an internal ellipse (xmit_help_point, 0x33a550)");
                }
                let curve = self.frustum_ellipse_evaluator(base.app, t, view.epsilon);
                crate::construct::offset::build_offset_data(curve, None, d, view.epsilon).point
            }
            // An offset of an ellipse with no query: `DCM2_offset_curve::parametric_evaluator` (0x5d8b60) of the
            // cached base ellipse and the offset distance.
            GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => {
                let geometry = self.s.bond_geometry(g);
                crate::construct::ellipse::help_parameter_point(&geometry, help, &view)
            }
            kind => not_ported(&format!(
                "the help parameter of a d node on the geometry type {} (xmit_help_point, 0x33a550)",
                kind.0
            )),
        }
    }

    /// `DCM2_ellipse::parametric_evaluator` (0x443870) of the ellipse of the application `app` at t, with the manager
    /// globals byte +146 set: the answers of `ellipse_direction` (then `D3U_normalise`), `ellipse_major_radius`,
    /// `ellipse_minor_radius`, and `ellipse_center`, in this sequence. With d, a, b, and c of these answers, A = a·d
    /// (or (0, 0) if a < ε) and B = (−b)·(d.y, −d.x) (or (0, 0) if b < ε): P = (c + A·cos t) + B·sin t,
    /// P′ = (−A)·sin t + B·cos t, and P″ = (−A)·cos t − B·sin t. O(1).
    fn frustum_ellipse_evaluator(
        &self,
        app: dcm_types::AppPtr,
        t: f64,
        epsilon: f64,
    ) -> crate::construct::spline_root::CurveDerivatives {
        let (s, c) = d3u::maths::sincos(t);
        let [x, y] = self.s.app.ellipse_direction(app);
        let d = Vec2::new(x, y).normalised();
        let a = self.s.app.ellipse_major_radius(app);
        let major = if a < epsilon { Vec2::ZERO } else { d * a };
        let b = self.s.app.ellipse_minor_radius(app);
        let [x, y] = self.s.app.ellipse_center(app);
        let minor = if b < epsilon {
            Vec2::ZERO
        } else {
            Vec2::new(d.y, -d.x) * -b
        };
        let centre = Vec2::new(x, y);
        crate::construct::spline_root::CurveDerivatives {
            point: (centre + major * c) + minor * s,
            first: (-major) * s + minor * c,
            second: (-major) * c - minor * s,
        }
    }

    /// The `FPARAMETRIC TAG` of `xmit_help_point` (0x33a550) for a help point on `g` with no t d node and no p node:
    /// the tag of the part parent of the original (slot 62) of `g` minus 1, or −1 with no tag, minus the number of
    /// the interpolation conditions of `g` (the list `ic_list` of the node data, each with the byte +218 clear).
    /// Thus a spline gives the tag of its `CLASS SPLINE_GEOMETRY`. O(t + m) in the tags and the conditions.
    fn parametric_tag(&self, g: Id<GNode>) -> i32 {
        let tag = self.g_tag(self.s.split_original(g));
        let tag = if tag == 0 { -1 } else { tag - 1 };
        let conditions = if self.s.geometry(g).kind == GeometryKind::SPLINE {
            self.s.spline(g).conditions.len()
        } else {
            0
        };
        tag - i32::try_from(conditions).unwrap_or(i32::MAX)
    }

    /// The checks of the near point of a dimension of `xmit_dnodes` (0x33dda0) between the two g nodes of an end: the
    /// near point on the end is `DCM2_gm_near_point(&v87, &v80, other geometry, geometry of the end)`, which the port
    /// has for the points, the lines, and the circles.
    ///
    /// # Panics
    ///
    /// For a curve at the end (the other end is not a curve: `end_vector` takes that case first), an offset node, and
    /// an ellipse (task B.7, part b), and for a geometry that is not a geometry.
    fn near_point_checks(&self, g1: Id<GNode>, g2: Id<GNode>) {
        for g in [g1, g2] {
            let geometry = self.s.geometry(g);
            if geometry.type_bit & NOT_GEOMETRY != 0 {
                not_ported("the near points of a dimension of a node that is not a geometry");
            }
            if geometry.type_bit & 0x000D_0070 != 0 || geometry.kind == GeometryKind::ELLIPSE {
                not_ported(&format!(
                    "the near points of a dimension of the geometry type {} (xmit_dnodes, 0x33dda0)",
                    geometry.kind.0
                ));
            }
            if self.s.g_nodes[g].offset_parent.is_some() {
                not_ported("the near points of a dimension of an offset node (xmit_dnodes, 0x33dda0)");
            }
        }
    }

    /// `DCM2_gm_near_point(&q, a, b, null)` (0x5ccef0) with the reads of the writer (the frustum for a geometry of
    /// the application): the result is the near point on `b` and the near point q on `a`.
    ///
    /// - A point `b`: its position, and the projection of the position onto `a` ([`Self::projected_point`]).
    /// - A line `b`: `line_near_point` (0x5cdba0). A circle `b`: `circle_near_point` (0x5cdca0).
    /// - Each other type: (1, 0), and q stays (0, 0).
    fn near_point(&mut self, a: Id<GNode>, b: Id<GNode>) -> (Vec2, Vec2) {
        match self.s.geometry(b).kind {
            GeometryKind::POINT => {
                let p = self.point(b);
                (p, self.projected_point(p, a))
            }
            GeometryKind::LINE => self.line_near_point(a, b),
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => self.circle_near_point(a, b),
            GeometryKind::CIRCULAR_PATTERN | GeometryKind::ELLIPSE | GeometryKind(18..=21) => not_ported(&format!(
                "DCM2_gm_near_point (0x5ccef0) of the geometry type {}",
                self.s.geometry(b).kind.0
            )),
            _ => (Vec2::new(1.0, 0.0), Vec2::ZERO),
        }
    }

    /// `DCM2_gm_projected_point(p, g, null)` (0x5c4bb0) with the reads of the writer: the position of a point, the
    /// projection onto a line, `c + r·D3U_normalise(p − c)` for a circle, and (0, 0) for each other type.
    fn projected_point(&mut self, p: Vec2, g: Id<GNode>) -> Vec2 {
        match self.s.geometry(g).kind {
            GeometryKind::POINT => self.point(g),
            GeometryKind::LINE => self.ln_projected_point(p, g),
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
                let c = self.centre(g);
                let u = (p - c).normalised();
                let r = self.radius(g);
                c + u * r
            }
            GeometryKind::CIRCULAR_PATTERN | GeometryKind::ELLIPSE | GeometryKind(19) => not_ported(&format!(
                "DCM2_gm_projected_point (0x5c4bb0) of the geometry type {}",
                self.s.geometry(g).kind.0
            )),
            _ => Vec2::ZERO,
        }
    }

    /// `DCM2_ln_projected_point(p, line)` (0x5c2d40) with the reads of the writer: the base point b (slot 51), the
    /// direction d (slot 52), n = (d.y, −d.x), and `p − n·((p − b)·n)`.
    fn ln_projected_point(&mut self, p: Vec2, line: Id<GNode>) -> Vec2 {
        let b = self.line_point(line);
        let d = self.line_direction(line);
        let n = Vec2::new(d.y, -d.x);
        let k = (p - b).dot(n);
        p - n * k
    }

    /// `line_near_point(&q, a, line, null)` (0x5cdba0): a line `a` gives q = its base point (slot 51), a point `a` its
    /// position. Then the point on the line is the projection of q. Each other type asks [`Self::near_point`] with
    /// the two geometries in the opposite sequence.
    fn line_near_point(&mut self, a: Id<GNode>, line: Id<GNode>) -> (Vec2, Vec2) {
        let q = match self.s.geometry(a).kind {
            GeometryKind::LINE => self.line_point(a),
            GeometryKind::POINT => self.point(a),
            GeometryKind::CIRCULAR_PATTERN => not_ported("line_near_point (0x5cdba0) of a circular pattern"),
            _ => {
                let (on_a, on_line) = self.near_point(line, a);
                return (on_line, on_a);
            }
        };
        (self.ln_projected_point(q, line), q)
    }

    /// `circle_near_point(&q, a, circle, null)` (0x5cdca0) with the reads of the writer in the sequence of the
    /// original: the centre c of the circle first, then the case of the type of `a`. L is the linear resolution
    /// (manager globals +88), and each compare with L is `comisd` with `jbe`.
    fn circle_near_point(&mut self, a: Id<GNode>, circle: Id<GNode>) -> (Vec2, Vec2) {
        use crate::branch::jbe;
        let linear = self.s.globals.resolutions.linear;
        let c0 = self.centre(circle);
        match self.s.geometry(a).kind {
            GeometryKind::POINT => {
                let q = self.point(a);
                let c = self.centre(circle);
                let u = (q - c).normalised();
                let r = self.radius(circle);
                (c + u * r, q)
            }
            GeometryKind::LINE => {
                let c = self.centre(circle);
                let q = self.ln_projected_point(c, a);
                if jbe(linear, (q - c0).length()) {
                    let c = self.centre(circle);
                    let u = (q - c).normalised();
                    let r = self.radius(circle);
                    return (c + u * r, q);
                }
                let r = self.radius(circle);
                let d = self.line_direction(a);
                (Vec2::new(d.y, -d.x) * r + c0, q)
            }
            GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
                let s = self.centre(a);
                let c = self.centre(circle);
                let distance = (s - c).length();
                let off_first = jbe(linear, (distance - self.radius(circle)).abs());
                let off = off_first || {
                    let c2 = self.centre(a);
                    let distance = (c0 - c2).length();
                    jbe(linear, (distance - self.radius(a)).abs())
                };
                if !off {
                    return (s, c0);
                }
                let c = self.centre(circle);
                let distance = (s - c).length();
                let inner = jbe(linear, (distance - self.radius(circle)).abs()) && {
                    let r = self.radius(circle);
                    self.radius(a) <= r
                };
                if inner {
                    let c = self.centre(circle);
                    let u = (s - c).normalised();
                    let r = self.radius(circle);
                    let p = c + u * r;
                    let c2 = self.centre(a);
                    let u2 = (p - c2).normalised();
                    let r2 = self.radius(a);
                    (p, c2 + u2 * r2)
                } else {
                    let c2 = self.centre(a);
                    let u = (c0 - c2).normalised();
                    let r2 = self.radius(a);
                    let q = c2 + u * r2;
                    let c = self.centre(circle);
                    let u = (q - c).normalised();
                    let r = self.radius(circle);
                    (c + u * r, q)
                }
            }
            GeometryKind::CIRCULAR_PATTERN => not_ported("circle_near_point (0x5cdca0) of a circular pattern"),
            _ => {
                let (on_a, on_circle) = self.near_point(circle, a);
                (on_circle, on_a)
            }
        }
    }

    /// `write_dimension(d, &position, number, expression, globals, help points, feet)` (0x33d2c0) with no help point:
    /// [`Self::write_constraint`], then the integers of the node and of its bonds, and for a dimension
    /// (`a_dimension`) the lines of the dimension: the tag of the centre point, the root, the distance of the text,
    /// the ratio, the sector of an angle, the sense, the expression tag, the directed distance, the angle lines, the
    /// variable, the half spaces, the dd alignment, and the resolving bias of the variable.
    fn write_dimension(&mut self, d: Id<DNode>, number: i32, expression: i32, tags: &HelpPointTags) {
        let position = self.next_position();
        self.write_constraint(d, position);
        // The tags of the help points (decompiled lines 58 thru 160): for each end with a tag, `HP_DATA%d TAG` with
        // the tag of the `CLASS HELP_POINT_DATA`, then `FOOT%d TAG` with the tag of its `CLASS POINT`
        // (`write_entry(name, int, int)`, 0x337b40: `snprintf` of the name with the end, then ` %d`).
        for k in 0..2 {
            if tags.data[k] != 0 {
                self.lines.entry_int(&format!("HP_DATA{} TAG", k + 1), tags.data[k]);
            }
            if tags.points[k] != 0 {
                self.lines.entry_int(&format!("FOOT{} TAG", k + 1), tags.points[k]);
            }
        }
        let node = &self.s.d_nodes[d];
        let (h1, h2) = (self.s.bonds[node.bonds[0]].number, self.s.bonds[node.bonds[1]].number);
        let partition = self.partition_number(self.s.partition_of_d(d));
        self.lines.entry_int("FDEBUG_INT", number);
        self.lines.entry_int("FDEBUG_H_INT1", h1);
        self.lines.entry_int("FDEBUG_H_INT2", h2);
        self.lines.entry_int("FPARTITION", partition);
        if crate::numeric::cache::a_dimension(self.s.d_nodes[d].kind) {
            self.dimension_lines(d, expression);
        }
        self.lines.separator();
    }

    /// The lines of a dimension in `write_dimension` (0x33d2c0, decompiled lines 169 thru 279).
    ///
    /// `DISTANCE` is 0.0 if one of the two g nodes is an offset node (node data slot 12, `offset_node`). Else it is
    /// D = 0.025·L/A (L and A are the linear and the angular resolutions). With a model box that has a point, m is
    /// 0.125 times its maximum side, and the distance is D if L ≥ m (`cmpgesd`, false for a NaN), else m.
    ///
    /// # Panics
    ///
    /// For a directed distance and the half spaces (task B.7, part b).
    fn dimension_lines(&mut self, d: Id<DNode>, expression: i32) {
        let node = &self.s.d_nodes[d];
        let (data, kind, bonds) = (node.data, node.kind.0, node.bonds);
        let g1 = self.s.initial_g_node(bonds[0]);
        let g2 = self.s.initial_g_node(bonds[1]);
        let variable = self.s.dimension_variables.get(&d).copied();
        self.lines.entry_int("FCENTRE TAG", self.tag - 4);
        self.lines.entry_int("N_ROOT", 0);
        let offset = |g: Id<GNode>| self.s.g_nodes[g].offset_parent.is_some();
        let distance = if offset(g1) || offset(g2) {
            0.0
        } else {
            let r = self.s.globals.resolutions;
            let text = 0.025 * r.linear / r.angular;
            if self.model_box.set {
                let m = 0.125 * self.model_box.max_side();
                if r.linear >= m { text } else { m }
            } else {
                text
            }
        };
        self.lines.entry_double("DISTANCE", distance);
        self.lines.entry_double("RATIO", 0.5);
        if data.kind.0 == 1 {
            self.lines.entry_int("FSECTOR", 100);
        }
        self.lines.entry_int("FANTICLOCKWISE", 1);
        if expression != 0 {
            self.lines.entry_int("FEXPRESSION TAG", expression);
        }
        // `DCM2_d_node::directed_distance` (0x408630): a DISTANCE or a type 38 reads the dimension data
        // (`DCM2_dimension_data::directed_distance`, 0x3845d0). With the byte +146 set, a dimension of the application
        // asks the frustum (`directed_distance`) if its flag word has the bit 2, and a dimension with no application
        // pointer reads its directed record. The type 0 and the type 1 give no line, thus the record does not change
        // (`reset_dir_dist_data` comes only with a line).
        // With the byte +146 clear, each dimension reads its directed record (+64): the type of the record and its
        // direction, or the type 0 with no record.
        if kind == 0 || kind == 38 {
            let answer = if self.asks() && data.has_app {
                if data.flags & flags::CURVE_DISTANCE != 0 {
                    let answer = self.s.app.directed_distance(self.s.d_nodes[d].app);
                    (answer.kind.0, answer.direction)
                } else {
                    (0, [0.0, 0.0])
                }
            } else if self.asks() {
                if data.directed.is_some() {
                    not_ported("the directed record of a dimension with no application pointer in write_dimension");
                }
                (0, [0.0, 0.0])
            } else {
                data.directed.map_or((0, [0.0, 0.0]), |record| {
                    (record.kind, [record.direction.x, record.direction.y])
                })
            };
            match answer.0 {
                0 => {}
                1 => {
                    self.lines.entry_vector("FDIRECTION", answer.1);
                    self.lines.entry_int("FDIRECTED", 1);
                }
                other => not_ported(&format!(
                    "the directed distance of the type {other} of write_dimension (0x33d2c0)"
                )),
            }
        }
        if data.kind.0 == 1 {
            self.lines.entry_int("FDCM_ANGLE", 1);
            // `DCM2_variable::angle_start_value` (0xb7b830): the start value (+56) for the angle status (+136) 1.
            if let Some(v) = variable.filter(|_| kind == 1) {
                let public = self.s.public_variable(v);
                if public.angle_status == 1 {
                    self.lines.entry_double("START_ANGLE", public.start);
                }
            }
        }
        if let Some(v) = variable {
            self.lines.entry_int("FVAR_DEBUG_INT", self.s.g_nodes[v].number);
        }
        // Slot 321, `DCM2_d_node::get_half_space_for_xmt(out, 2)` (0x400b00): a DISTANCE or a d node of the types 13,
        // 38, and 43 reads the cached half spaces (+92, +96). With the byte +146 set, a dimension of the application
        // asks the frustum (`DCM2_frustum_wrapper::dimension_half_space`, 0x560f50, slot 116 of the frustum) with the
        // two geometries of its bonds. Each other type gives 0 and 0. Then `half_space_set` (0x40e730) reads the
        // cached half spaces.
        let half_spaces = if matches!(kind, 0 | 13 | 38 | 43) {
            if self.asks() && data.has_app {
                let app = self.s.d_nodes[d].app;
                let (g1_app, g2_app) = (self.s.geometry(g1).app, self.s.geometry(g2).app);
                let (first, second) = self.s.app.dimension_half_space(app, g1_app, g2_app, (true, true));
                [first.0, second.0]
            } else {
                data.half_spaces
            }
        } else {
            [0, 0]
        };
        if data.half_spaces != [0, 0] {
            for (name, value) in [("FHS_1", half_spaces[0]), ("FHS_2", half_spaces[1])] {
                let text = text_or_stop(texts::DCM_half_space(value), "DCM_half_space", value);
                self.lines.entry_text(name, text);
            }
        }
        // `DCM2_d_node::dd_alignment` (0x40e8d0) reads +56: 1 gives `DCM_ALIGNMENT_ALIGN`, 2 gives
        // `DCM_ALIGNMENT_ANTI_ALIGN`, and each other value `DCM_ALIGNMENT_NOT_SPECIFIED`.
        let alignment = match data.dd_alignment_state {
            1 => 2,
            2 => 3,
            _ => 0,
        };
        let text = text_or_stop(texts::DCM_alignment(alignment), "DCM_alignment", alignment);
        self.lines.entry_text("FDD_ALIGNMENT_TYPE", text);
        if let Some(v) = variable {
            let (bias, weight) = self.resolving_bias(v);
            if bias & !2 == 0 {
                let value = if bias == 0 { 1 } else { 2 };
                let text = text_or_stop(texts::DCM_transform_bias(value), "DCM_transform_bias", value);
                self.lines.entry_text("TRANSFORM_BIAS", text);
                self.lines.entry_double("TRANSFORM_BIAS_VALUE", weight);
            }
        }
    }

    /// The value of the dimension data `data` of a node with the application pointer `app`
    /// (`DCM2_dimension_data::value`, 0x384310, with the byte +146 set).
    fn data_value(&self, data: &DimensionData, app: dcm_types::AppPtr) -> f64 {
        if !data.has_value() {
            return 0.0;
        }
        if self.asks() && data.has_app {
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
        // The third geometry of a PATTERNED d node (the pattern node) has no line of its own here. A SYMMETRIC and a
        // MIDPOINT d node write their third geometry as `FMID_G TAG`. The star of these three types has no line.
        // An EQUAL_DISTANCE (13) keeps g3 and g4, the internal dimension data of g3 and g4, and after slot 89 its
        // equal size. An ARC_LENGTH (31) keeps its circle at +312.
        let three = matches!(kind, 9 | 14 | 16) || (kind == 31 && node.extra[0].is_some());
        let equal_distance = kind == 13
            && matches!(
                node.equal,
                None | Some(crate::system::equal_distance::EqualLink::Owner { .. })
            )
            && node.extra.iter().all(Option::is_some)
            && node.internal.is_some();
        // A PATTERNED_2D (26) keeps its 2D pattern node, and an EQUAL_RELATIVE_TRANSFORM (30) its relative transform
        // node and its star, in the records of the port.
        let special = match kind {
            17 => self.s.p_nodes.equal_parameters.contains_key(&d),
            26 => self.s.patterned_2d_d(d).is_some(),
            30 => self.s.equal_relative_transform_d(d).is_some(),
            _ => false,
        };
        let plain = node.equal_derivative.is_none()
            && node.normal.is_none()
            && (special || node.star.is_none() || matches!(kind, 9 | 14 | 16))
            && (node.equal.is_none() || equal_distance)
            && (special || node.extra == [None, None] || (three && node.extra[1].is_none()) || equal_distance)
            && (node.internal.is_none() || equal_distance)
            && (kind != 13 || equal_distance)
            && (special || !matches!(kind, 26 | 30 | 38))
            && (kind == 16) == self.s.patterned_d(d).is_some();
        if !plain {
            let parts = [
                ("an equal derivative", node.equal_derivative.is_some()),
                ("a normal", node.normal.is_some()),
                ("a star", node.star.is_some() && !three),
                ("an equal link", node.equal.is_some()),
                (
                    "more geometries",
                    node.extra != [None, None] && !(three && node.extra[1].is_none()),
                ),
                ("an internal dimension", node.internal.is_some()),
                ("no pattern data", kind == 16 && self.s.patterned_d(d).is_none()),
            ];
            let with: Vec<&str> = parts.iter().filter(|part| part.1).map(|part| part.0).collect();
            not_ported(&format!(
                "write_constraint (0x33bde0) of the d node of the type {kind} (with {})",
                if with.is_empty() {
                    "no other part".to_owned()
                } else {
                    with.join(", ")
                }
            ));
        }
        self.write_idimension(&data, app);
        self.set_tag(Tagged::D(d), self.tag);
        let g1 = self.s.initial_g_node(bonds[0]);
        let g2 = self.s.initial_g_node(bonds[1]);
        let g2_not_geometry = self.s.geometry(g2).type_bit & NOT_GEOMETRY != 0;
        let dimension = crate::numeric::cache::a_dimension(self.s.d_nodes[d].kind);
        let tag = self.next_tag();
        self.lines.entry_int(
            if kind == 9 {
                "CLASS SYMMETRY_CONSTRAINT"
            } else if kind == 14 {
                "CLASS CENTERED_CONSTRAINT"
            } else if kind == 13 {
                "CLASS EQUAL_DIST_CONSTRAINT"
            } else if kind == 17 {
                "CLASS EQUAL_PARA_CONSTRAINT"
            } else if kind == 16 {
                "CLASS PATTERN_CONSTRAINT"
            } else if kind == 26 {
                "CLASS PATT2D_CONSTRAINT"
            } else if kind == 30 {
                "CLASS EQUAL_RELATIVE_TRANSFORM"
            } else if kind == 31 {
                "CLASS ARC_LENGTH_DIMENSION"
            } else if dimension {
                "CLASS DIMENSION"
            } else if g2_not_geometry {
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
        self.lines.entry_int("VISIBLE", if dimension { 2 } else { 0 });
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
        if matches!(kind, 9 | 14) {
            // The axis of a SYMMETRIC (slot 287, `symmetry_axis`, +312) or the third geometry of a MIDPOINT (slot 175,
            // +320): the tag of its part parent, or 0.
            let third = self.s.d_nodes[d].extra[0];
            let tag = third.map_or(0, |g| self.g_tag(g));
            self.lines.entry_int("FMID_G TAG", tag);
        }
        if kind == 13 {
            self.equal_distance_lines(d);
        }
        if kind == 31 {
            self.arc_length_lines(d);
        }
        if let Some(equal) = self.s.p_nodes.equal_parameters.get(&d).copied() {
            // Slots 176 and 177 (`eq_dist_gn3`, `eq_dist_gn4`) give the geometries of the second p node, and slots
            // 180 and 181 (`eq_para_pn1`, `eq_para_pn2`) the two p nodes: the tag of a p node is its tag in the tag
            // list (the tag of its help point data), or 0.
            self.lines.entry_int("FEND_3 TAG", self.g_tag(equal.geometries[0]));
            self.lines.entry_int("FEND_4 TAG", self.g_tag(equal.geometries[1]));
            self.lines
                .entry_int("FPN_1 TAG", self.tag_of(Tagged::P(equal.p_nodes[0])));
            self.lines
                .entry_int("FPN_2 TAG", self.tag_of(Tagged::P(equal.p_nodes[1])));
        }
        if kind == 26 {
            self.pattern_2d_lines(d, [g1, g2]);
        }
        if let Some(ert) = self.s.equal_relative_transform_d(d).copied() {
            // Slot 295 (`relative_transform_node`, +312) of an EQUAL_RELATIVE_TRANSFORM.
            self.lines.entry_int("FRELATIVE_TRANSFORM TAG", self.g_tag(ert.node));
        }
        if let Some(patterned) = self.s.patterned_d(d).copied() {
            // Slot 290 (`pattern_node`) gives the pattern node, and slot 23 of the data
            // (`DCM2_patterned_dimension_data::pattern_multiplier()`, 0x380370) the multiplier: with the manager
            // globals byte +146 set, slot 27 of an internal dimension (+136), else frustum slot 35
            // (`pattern_multiplier`) with the pointers of the d node and of its two geometries (+32, +40).
            self.lines.entry_int("FPATTERN_NODE TAG", self.g_tag(patterned.pattern));
            // With the byte +146 clear, the cached multiplier of the dimension data (+144).
            let multiplier = match patterned.internal_multiplier {
                _ if !self.asks() => patterned.multiplier,
                Some(multiplier) => multiplier,
                None => {
                    let g1_app = self.s.geometry(g1).app;
                    let g2_app = self.s.geometry(g2).app;
                    self.s.app.pattern_multiplier(app, g1_app, g2_app)
                }
            };
            self.lines.entry_int("FMULTIPLIER", multiplier);
        }
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let label = self.label(d_handle(d));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::D(d)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        let variable = self.s.dimension_variables.contains_key(&d);
        // An ARC_LENGTH with option 10340 (`FALLOW_RIGID_ARC_LENGTH`) and a CURVE_LENGTH with option 10330
        // (`FALLOW_RIGID_CURVE_LENGTH`) also give the line.
        let options = &self.s.globals.options;
        let rigid_kind =
            kind <= 1 || (kind == 31 && options.get(10340) != 0) || (kind == 25 && options.get(10330) != 0);
        if rigid_kind && !variable {
            self.write_rigid(&data, app, self.s.d_nodes[d].rigid);
        }
    }

    /// The lines of a PATTERNED_2D (26) in `write_constraint` (0x33bde0): the tag of its 2D pattern node (slot 214,
    /// then slot 217 `patt2d_g_node`, +312), then `FMULT1` and `FMULT2` of
    /// `DCM2_patt2d_dimension_data::patt2d_multipliers` (slot 26, 0x380950) with the geometries of the two bonds.
    ///
    /// With the manager globals byte +146 set, a dimension of the application asks frustum slot 36
    /// (`pattern_2d_multipliers`) with the pointers of the d node and of the geometries of its two ends (+32, +40).
    /// The geometries of the bonds are the two ends, thus the signs do not change.
    ///
    /// # Panics
    ///
    /// For a d node with no application pointer: slot 28 of the internal dimension object (+136) is not measured
    /// (task B.7, part b).
    fn pattern_2d_lines(&mut self, d: Id<DNode>, [g1, g2]: [Id<GNode>; 2]) {
        let pattern = self
            .s
            .patterned_2d_d(d)
            .unwrap_or_else(|| not_ported("a PATTERNED_2D d node with no 2D pattern data"))
            .pattern;
        self.lines.entry_int("FPATT2D_G_NODE TAG", self.g_tag(pattern));
        if !self.asks() {
            // With the byte +146 clear, the cached multipliers of the dimension data (+144, +148).
            let [m1, m2] = self
                .s
                .patterned_2d_d(d)
                .unwrap_or_else(|| not_ported("a PATTERNED_2D d node with no 2D pattern data"))
                .multipliers;
            self.lines.entry_int("FMULT1", m1);
            self.lines.entry_int("FMULT2", m2);
            return;
        }
        let node = &self.s.d_nodes[d];
        if !node.data.has_app {
            not_ported("the multipliers of the internal dimension of a PATTERNED_2D d node (slot 28 of +136)");
        }
        let app = node.app;
        let (g1_app, g2_app) = (self.s.geometry(g1).app, self.s.geometry(g2).app);
        let (m1, m2) = self.s.app.pattern_2d_multipliers(app, g1_app, g2_app);
        self.lines.entry_int("FMULT1", m1);
        self.lines.entry_int("FMULT2", m2);
    }

    /// The lines of an EQUAL_DISTANCE (13) in `write_constraint` (0x33bde0): the tags of g3 (slot 176,
    /// `eq_dist_gn3`, +312) and g4 (slot 177, `eq_dist_gn4`, +320), then the four half spaces of
    /// `DCM2_equal_dimension_d_node::get_half_space_for_xmt(out, 4)` (0x465760).
    ///
    /// The half spaces 1 and 2 are the cached half spaces (+92, +96) of the dimension data, and the half spaces 3
    /// and 4 the cached half spaces of the internal dimension data of g3 and g4 (+328). With the manager globals byte
    /// +146 set, `DCM2_frustum_wrapper::dimension_half_space` (0x560f50) of each data with an application pointer
    /// asks `equal_distance_half_space` (the type 13) with the geometries of g1 and g2, then of g3 and g4.
    fn equal_distance_lines(&mut self, d: Id<DNode>) {
        let node = &self.s.d_nodes[d];
        let [Some(g3), Some(g4)] = node.extra else {
            not_ported("an EQUAL_DISTANCE d node with no g3 or g4 in write_constraint (0x33bde0)");
        };
        let (data, app, bonds) = (node.data, node.app, node.bonds);
        let internal = node
            .internal
            .as_deref()
            .copied()
            .unwrap_or_else(|| not_ported("an EQUAL_DISTANCE d node with no internal dimension data"));
        self.lines.entry_int("FEND3 TAG", self.g_tag(g3));
        self.lines.entry_int("FEND4 TAG", self.g_tag(g4));
        let g1 = self.s.initial_g_node(bonds[0]);
        let g2 = self.s.initial_g_node(bonds[1]);
        let mut half_spaces = [
            data.half_spaces[0],
            data.half_spaces[1],
            internal.half_spaces[0],
            internal.half_spaces[1],
        ];
        for (pair, (source, [a, b])) in [(&data, [g1, g2]), (&internal, [g3, g4])].into_iter().enumerate() {
            if !self.asks() || !source.has_app {
                continue;
            }
            if source.flags & flags::VALUE_ARGUMENT != 0 {
                not_ported("the half spaces of an EQUAL_DISTANCE of the PGM in write_constraint (0x33bde0)");
            }
            let (ga, gb) = (self.s.geometry(a).app, self.s.geometry(b).app);
            let (first, second) = self.s.app.equal_distance_half_space(app, ga, gb, (true, true));
            half_spaces[2 * pair] = first.0;
            half_spaces[2 * pair + 1] = second.0;
        }
        for (k, value) in half_spaces.into_iter().enumerate() {
            let text = text_or_stop(texts::DCM_half_space(value), "DCM_half_space", value);
            self.lines.entry_text(&format!("FHS_{}", k + 1), text);
        }
    }

    /// The lines of an ARC_LENGTH (31) in `write_constraint` (0x33bde0): the tag of the circle (slot 178,
    /// `arc_length_cir_gn`, +312), and the winding angle (slot 179, `DCM2_arc_length_d_node::winding_angle`,
    /// 0x283df0). With the manager globals byte +146 set, the winding angle asks `winding_angle_start_value` with the
    /// angle +344: an answer of 0 keeps the angle.
    fn arc_length_lines(&mut self, d: Id<DNode>) {
        let circle = self.s.d_nodes[d].extra[0]
            .unwrap_or_else(|| not_ported("an ARC_LENGTH d node with no circle in write_constraint (0x33bde0)"));
        self.lines.entry_int("FEND_ARC TAG", self.g_tag(circle));
        let angle = self
            .s
            .arc_lengths
            .get(&d)
            .map_or(crate::system::arc_length::DEFAULT_WINDING_ANGLE, |data| {
                data.winding_angle
            });
        // With the byte +146 clear, the angle +344.
        let angle = if self.asks() {
            let (code, value) = self.s.app.winding_angle_start_from(self.s.d_nodes[d].app, angle);
            if code != 0 { value } else { angle }
        } else {
            angle
        };
        self.lines.entry_double("FWINDING_ANGLE", angle);
    }

    /// The `FRIGID` line of a dimension with no variable: `DCM2_dimension_data::dimension_rigid` (0x385f60) asks the
    /// application for a node with an application pointer. A value of the PGM with the rigid bit also gives the line.
    fn write_rigid(&mut self, data: &DimensionData, app: dcm_types::AppPtr, rigid_bit: bool) {
        let rigid = if self.asks() && data.has_app {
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
            // `DCM2_dimension_data::tan_alignment` (0x385e60): the cached alignment (+80) with the byte +146 clear.
            let value = if self.asks() && data.has_app {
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
            // `DCM2_dimension_data::pp_alignment` (0x385d50): the frustum wrapper with no internal source (+136). A
            // SYMMETRIC asks `symmetry_alignment` (measured in the api sessions 1968 and 2780).
            let value = if self.asks() && data.has_app && data.internal_source.is_none() {
                let v = crate::system::nodes::VNode::D(d);
                self.s.frustum_pp_alignment(v, app, kind, data.flags)
            } else {
                data.alignments[0]
            };
            let text = text_or_stop(texts::DCM_alignment(value), "DCM_alignment", value);
            self.lines.entry_text("ALIGNMENT", text);
        }
    }

    /// `write_entry("STATUS", v, status)` (0x33a0b0): the public status and the internal status of a d node.
    fn write_d_status(&mut self, d: Id<DNode>) {
        let slot = self.status_slot_of(self.s.partition_of_d(d));
        let node = &self.s.d_nodes[d];
        let (status, internal) = (node.status, node.s_status[slot]);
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
            match kind {
                ..=31 | 35.. if kind != 37 => self.radius_node(r),
                32..=34 => self.r_constraint_node(r),
                _ => not_ported(&format!("the r node of the type {kind} of xmit_rnodes (0x33ef30)")),
            }
        }
    }

    /// The r node of `xmit_rnodes` (0x33ef30, decompiled lines 385 thru 531) with a type from 32 to 34: the dimension
    /// blocks with no `DIMENSION_IS_POSITIVE`, then a `CLASS SET_CONSTRAINT` for a set (the type bits 0x4000380 of
    /// the geometry of its g node, +240) or a `CLASS CONSTRAINT`, with its status, its handle, the tag of the end
    /// (`FEND_1 TAG`, or `FEND_SET TAG` after the partition for a set), its labels, and its integers.
    fn r_constraint_node(&mut self, r: Id<RNode>) {
        let slot = self.status_slot_of(self.s.partition_of_r(r));
        let node = &self.s.r_nodes[r];
        let (number, g, data, app, kind) = (node.number, node.g_node, node.data, node.app, node.kind.0);
        let (status, internal) = (node.status, node.s_status[slot]);
        let hr_number = self.s.radius_bonds[node.bond].number;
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
        let set = self.s.geometry(g).type_bit & SET_TYPES != 0;
        self.set_tag(Tagged::R(r), self.tag);
        let tag = self.next_tag();
        self.lines.entry_int(
            if set {
                "CLASS SET_CONSTRAINT"
            } else {
                "CLASS CONSTRAINT"
            },
            tag,
        );
        self.s.r_nodes[r].number = self.tag - 1;
        let position = self.next_position();
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 0);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        self.write_v_status(status, internal);
        let handle = self.handle(r_handle(r));
        self.lines.entry_int("NODE_HANDLE", handle);
        if !set {
            self.lines.entry_int("FEND_1 TAG", self.g_tag(g));
        }
        self.lines.entry_int("FDIMENSION TAG", self.tag - 3);
        self.lines.entry_int("FDIMENSION_INFO TAG", self.tag - 2);
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let label = self.label(r_handle(r));
        self.lines.entry_pointer("DCM_LABEL", label);
        self.lines.entry_int("FDEBUG_INT", number);
        self.lines.entry_int("FDEBUG_HR_INT", hr_number);
        let partition = self.partition_number(self.s.partition_of_r(r));
        self.lines.entry_int("FPARTITION", partition);
        if set {
            self.lines.entry_int("FEND_SET TAG", self.g_tag(g));
        }
        self.lines.separator();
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
        let bond = node.bond;
        let hr_number = self.s.radius_bonds[bond].number;
        let expression = self.write_expression(variable);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS POINT", tag);
        // The point is the geometry of the g node of the list of the radius bond (+120, the list +8, the node +24),
        // not of the g node of the r node: `gdb` measured a different geometry after a `dynamic_evaluate` in the
        // `ineq` session of the seed 709.
        let owner = self.s.radius_bonds[bond].g_node;
        let bits = self.s.geometry(owner).type_bit;
        if bits & NOT_GEOMETRY == 0 && bits & WITH_POSITION != 0 {
            let value = self.position_of(owner);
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
            let rigid = if self.asks() && data.has_app {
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
    /// position and the next row for [`Self::write_linear_equation`], an inequality (slot 160) takes them for
    /// [`Self::write_linear_inequality`] (the type 4) or [`Self::write_inequality`] (the type 2), and a non-linear
    /// equation takes the next row for [`Self::write_non_linear_equation`], which takes its positions itself. Then the
    /// integer of the node, the number of its partition, its handle, and the separator.
    pub(super) fn e_nodes(&mut self, nodes: &[Id<ENode>]) {
        for &e in nodes {
            match self.s.e_nodes[e].equation.kind {
                EType::LINEAR | EType::RIGID_LINEAR => {
                    let position = self.next_position();
                    let row = self.next_row();
                    self.write_linear_equation(e, position, row);
                }
                EType::NON_LINEAR => {
                    let row = self.next_row();
                    self.write_non_linear_equation(e, row);
                }
                // Slot 160 (`inequality`): slot 155 (`linear_expression`) gives `write_linear_inequality` for the type
                // 4 and `write_inequality` for the type 2.
                EType::RIGID_LINEAR_INEQUALITY => {
                    let position = self.next_position();
                    let row = self.next_row();
                    self.write_linear_inequality(e, position, row);
                }
                EType::INEQUALITY => {
                    let position = self.next_position();
                    let row = self.next_row();
                    self.write_inequality(e, position, row);
                }
                kind => not_ported(&format!("the e type {} of xmit_enodes (0x3449d0)", kind.0)),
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
        self.write_linear(e, position, row, false);
    }

    /// `write_linear_inequality(e, position, row)` (0x342780): the lines of [`Self::write_linear_equation`] with the
    /// `CLASS LINEAR_INEQUALITY`, no `RIGID_LINEAR_EQN`, and `>=0` at the end of the text.
    fn write_linear_inequality(&mut self, e: Id<ENode>, position: i32, row: i32) {
        self.write_linear(e, position, row, true);
    }

    /// `write_inequality(e, position, row)` (0x3445d0): the `CLASS INEQUALITY` (with no tagged node), its status, its
    /// place (100, 128 − 6 · row), its labels, and the text `min<=vk<=max` in `FSTRING`. O(n) in the variables.
    ///
    /// The variable is the g node of the first term of the stack (+240) with slot 309 (`variable_g`), if it is not a
    /// system node (slot 55). Then the bounds have the scale 180/π for a variable with angular freedoms (slot 83), and
    /// `k` is the place of the variable in the array of the variables (0 if it is not there). With no term or a system
    /// variable, the text has no variable and the scale is 1.0. A bound comes only if the equation object has it
    /// (slots 17 and 18, the bytes +40 and +41). `DCM2_inequality_e_node::minimum` (0x65b920) and `maximum` (0x65b950)
    /// call slots 15 and 16 of the equation object (0x45cc90, 0x45cc10): with the manager globals byte +146 set, the
    /// callbacks `inequality_minimum` and `inequality_maximum`, else the cached values (+48, +56).
    fn write_inequality(&mut self, e: Id<ENode>, position: i32, row: i32) {
        let tag = self.next_tag();
        self.lines.entry_int("CLASS INEQUALITY", tag);
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        let slot = self.e_status_slot(e);
        let node = &self.s.e_nodes[e];
        let (equation, status, internal) = (node.equation, node.status, node.s_status[slot]);
        let first = node.terms.first().map(|term| term.variable);
        self.write_v_status(status, internal);
        self.lines.entry_vector("FPOSITION", [100.0, f64::from(128 - 6 * row)]);
        self.lines.entry_pointer("USER_LABEL", equation.app.addr());
        let label = self.label(crate::system::delete::e_handle(e));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::E(e)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        let bounds = equation.bounds;
        let minimum = || {
            if !self.asks() {
                return bounds.minimum;
            }
            let mut value = bounds.minimum;
            let result = self.s.app.inequality_minimum(equation.app, &mut value);
            asked_bound(result, value, bounds.minimum)
        };
        let maximum = || {
            if !self.asks() {
                return bounds.maximum;
            }
            let mut value = bounds.maximum;
            let result = self.s.app.inequality_maximum(equation.app, &mut value);
            asked_bound(result, value, bounds.maximum)
        };
        let mut text = String::new();
        let variable = first.filter(|&v| self.s.is_variable_g(v) && !self.s.system_node(v));
        let scale = match variable {
            Some(v) => {
                let angle = self.s.is_public_variable(v) && self.s.public_variable(v).kind == 1;
                let scale = if angle { 57.295_779_513_082_32 } else { 1.0 };
                if bounds.has_minimum {
                    text.push_str(&xmit_double_text(minimum() * scale));
                    text.push_str("<=");
                }
                text.push_str(&format!("v{}", self.variable_index(v)));
                scale
            }
            None => {
                if bounds.has_minimum {
                    text.push_str(&xmit_double_text(minimum()));
                    text.push_str("<=");
                }
                1.0
            }
        };
        if bounds.has_maximum {
            text.push_str("<=");
            text.push_str(&xmit_double_text(maximum() * scale));
        }
        self.lines.entry_text("FSTRING", &text);
    }

    /// The shared code of `write_linear_equation` (0x3423d0) and `write_linear_inequality` (0x342780).
    fn write_linear(&mut self, e: Id<ENode>, position: i32, row: i32, inequality: bool) {
        self.set_tag(Tagged::E(e), self.tag);
        let tag = self.next_tag();
        let class = if inequality {
            "CLASS LINEAR_INEQUALITY"
        } else {
            "CLASS EQUATION"
        };
        self.lines.entry_int(class, tag);
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        let slot = self.e_status_slot(e);
        let node = &self.s.e_nodes[e];
        let (equation, status, internal) = (node.equation, node.status, node.s_status[slot]);
        // Slot 158 (`explicitly_rigid_linear_equation`): the type 3 of the `DCM2_linear_equation` (0x45d880).
        if !inequality {
            self.lines
                .entry_int("RIGID_LINEAR_EQN", i32::from(equation.kind == EType::RIGID_LINEAR));
        }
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
        let end = if inequality { ">=0" } else { "=0" };
        self.lines.entry_text("FSTRING", &format!("{}{end}", expression.text));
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
            // With the byte +146 clear, `DCM2_equation_coefficient::value` (0x45d470) gives the value +16 with no
            // offset.
            let c = if term.app.is_null() || !self.asks() {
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
        // With the byte +146 clear, `DCM2_linear_equation::value` (0x45c860) gives the constant +40 plus the offset +24.
        let mut constant = if self.asks() && equation.flags & 1 == 0 && !equation.app.is_null() {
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

    /// The slot of the internal statuses of the e node `e`: refer to [`Self::status_slot_of`].
    fn e_status_slot(&self, e: Id<ENode>) -> usize {
        self.status_slot_of(self.s.partition_of_e(e))
    }

    /// The number of a geometry in the names of a non-linear equation (`write_non_linear_equation` and
    /// `get_nl_equation`): the count of the variables (+144) plus the place from 1 of `g` among the g nodes of the
    /// array of `set_lists` (+88) with the geometry type of `g`, or 0 if `g` is not in the array. O(n) in the array.
    fn geometry_number(&self, g: Id<GNode>) -> i32 {
        let kind = self.s.geometry(g).kind;
        let mut rank = 0;
        for &other in &self.g_array {
            if self.s.geometry(other).kind == kind {
                rank += 1;
                if other == g {
                    let variables = i32::try_from(self.variables.len()).unwrap_or(i32::MAX);
                    return variables + rank;
                }
            }
        }
        0
    }

    /// `write_non_linear_equation(e, &position, row)` (0x343760): a `CLASS TEXT` for each geometry of the terms (the
    /// stack +240 from the index 0, each g node once, the original of each term with no system node and no variable),
    /// then the `CLASS NL_EQUATION` with its status, its place (100, 128 − 6·row), its labels, and the text of
    /// `get_nl_equation` (0x342f90). O(t·n) in the terms and the g nodes.
    ///
    /// The value of a `CLASS TEXT` is the letter of the geometry type (`p`, `l`, `c`, `e`, `f`, `b`, or `u`) and its
    /// number ([`Self::geometry_number`]), and `FMY_BGEOMETRY TAG` is the tag of the part parent of its original.
    ///
    /// # Panics
    ///
    /// For the p node terms (+248) and the g nodes of the type 27 (the p node of slot 279, task B.7, part b).
    fn write_non_linear_equation(&mut self, e: Id<ENode>, row: i32) {
        if self.s.p_nodes.e_terms.get(&e).is_some_and(|terms| !terms.is_empty()) {
            not_ported("the p node terms of write_non_linear_equation (0x343760)");
        }
        let terms = self.s.e_nodes[e].terms.clone();
        let mut written: Vec<Id<GNode>> = Vec::new();
        for term in &terms {
            let g = self.s.split_original(term.variable);
            if self.s.system_node(g) {
                continue;
            }
            let geometry = self.s.geometry(g);
            if geometry.type_bit & NOT_GEOMETRY != 0 || self.s.is_variable_g(g) || written.contains(&g) {
                continue;
            }
            written.push(g);
            let number = self.geometry_number(g);
            let letter = match geometry.kind.0 {
                0 => "p",
                1 => "l",
                2 => "c",
                3 => "e",
                4 => "f",
                6 => "b",
                27 => not_ported("the type 27 of write_non_linear_equation (0x343760)"),
                _ => "u",
            };
            let tag = self.next_tag();
            self.lines.entry_int("CLASS TEXT", tag);
            let position = self.next_position();
            self.lines.entry_int("POSITION", position);
            self.lines.entry_int("VISIBLE", 2);
            self.lines.entry_int("FVIS", 1);
            let picking = self.next_picking();
            self.lines.entry_int("PICKING_TAG", picking);
            self.lines.entry_text("VALUE", &format!("{letter}{number}"));
            self.lines
                .entry_int("FMY_BGEOMETRY TAG", self.g_tag(self.s.split_original(g)));
            self.lines.separator();
        }
        let tag = self.next_tag();
        self.lines.entry_int("CLASS NL_EQUATION", tag);
        let position = self.next_position();
        self.lines.entry_int("POSITION", position);
        self.lines.entry_int("VISIBLE", 2);
        self.lines.entry_int("FVIS", 1);
        let picking = self.next_picking();
        self.lines.entry_int("PICKING_TAG", picking);
        let slot = self.e_status_slot(e);
        let node = &self.s.e_nodes[e];
        let (app, status, internal) = (node.equation.app, node.status, node.s_status[slot]);
        self.write_v_status(status, internal);
        self.lines.entry_vector("FPOSITION", [100.0, f64::from(128 - 6 * row)]);
        self.lines.entry_pointer("USER_LABEL", app.addr());
        let label = self.label(crate::system::delete::e_handle(e));
        self.lines.entry_pointer("DCM_LABEL", label);
        if let Some(text) = self.text_label(Walked::E(e)) {
            self.lines.entry_text("TEXT_LABEL", &text);
        }
        let text = self.nl_equation_text(&terms);
        self.lines.entry_text("FSTRING", &text);
    }

    /// `get_nl_equation(e, text)` (0x342f90): `f(`, the names of the terms with `,` between them, and `)=0`. A
    /// variable gives `vk` (its place k in the array of the variables, or 0), and a component c of a geometry gives
    /// the name of the component (`p%d.x`, `l%d.a`, `c%d.r`, `e%d.m`, `f%d.y`, `b%d.v%d`, `u%d.v%d`, and the others),
    /// or an empty name for a component with no name. O(t·n) in the terms and the g nodes.
    fn nl_equation_text(&self, terms: &[crate::system::e_node::Term]) -> String {
        let mut text = String::from("f(");
        let mut first = true;
        for term in terms {
            let g = self.s.split_original(term.variable);
            if self.s.system_node(g) {
                continue;
            }
            let name = if self.s.is_variable_g(g) {
                format!("v{}", self.variable_index(g))
            } else {
                let n = self.geometry_number(g);
                let c = term.component.unwrap_or(0);
                let parts: (&str, &[&str]) = match self.s.geometry(g).kind.0 {
                    0 => ("p", &["x", "y"]),
                    1 => ("l", &["p", "a"]),
                    2 => ("c", &["x", "y", "r"]),
                    3 => ("e", &["x", "y", "a", "m", "n"]),
                    4 => ("f", &["x", "y", "a"]),
                    6 => ("b", &[]),
                    27 => not_ported("the type 27 of get_nl_equation (0x342f90)"),
                    _ => ("u", &[]),
                };
                match parts {
                    ("b" | "u", _) => format!("{}{n}.v{c}", parts.0),
                    (letter, names) => names
                        .get(c)
                        .map_or_else(String::new, |part| format!("{letter}{n}.{part}")),
                }
            };
            if !first {
                text.push(',');
            }
            text.push_str(&name);
            first = false;
        }
        text.push_str(")=0");
        text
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

/// The tags of the help points of the two ends of a d node in `xmit_dnodes` (0x33dda0, the arrays v77 and v78 of the
/// decompiled text): 0 for an end with no help point.
#[derive(Clone, Copy, Debug, Default)]
struct HelpPointTags {
    /// The tag of the `CLASS POINT` of each end (`FOOT%d TAG`)
    points: [i32; 2],
    /// The tag of the `CLASS HELP_POINT_DATA` of each end (`HP_DATA%d TAG`)
    data: [i32; 2],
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

/// The bound of `DCM2_inequality_e_node::minimum` (0x65b920) or `maximum` (0x65b950) after the callback
/// `inequality_minimum` or `inequality_maximum` with the result `result` and the written `value`: `value`, or the
/// cached bound (+48 for the minimum, +56 for the maximum) for the result 0. O(1).
///
/// A defect of the original: the two functions return the double of their stack frame (`[rsp+8]`), which only the
/// callback writes, and they do not read the result. A callback with the result 0 (no bound) thus leaves the
/// returned double unwritten, though the cached flag (+40 or +41, slots 17 and 18) of `write_inequality` (0x3445d0)
/// says that the bound exists. The port gives the cached bound, the value that the system solved with.
fn asked_bound(result: i32, value: f64, cached: f64) -> f64 {
    if result == 0 { cached } else { value }
}

/// `DCM2_enum_to_string(DCM_underdefined_g_status)` of the library: the name of one bit. The library has names for
/// the bits 0x10000 and 0x40000 thru 0x400000, which the header gives no text in `texts`.
///
/// # Panics
///
/// For a bit with no name: the original then calls `strlen` with a null pointer.
fn underdefined_name(bit: i32) -> &'static str {
    match bit {
        0x1_0000 => "DCM_G_SUPPORTS_RIGID_POSITION_UNDERDEFINED",
        0x4_0000 => "DCM_G_SUPPORTS_SCALABLE_ANGLE_UNDERDEFINED",
        0x8_0000 => "DCM_G_SUPPORTS_SCALABLE_POSITION_UNDERDEFINED",
        0x10_0000 => "DCM_SCALE2_UNDERDEFINED",
        0x20_0000 => "DCM_G_SUPPORTS_SCALABLE_SCALE2_UNDERDEFINED",
        0x40_0000 => "DCM_VALUE_UNDERDEFINED",
        _ => texts::DCM_underdefined_g_status(bit)
            .unwrap_or_else(|| not_ported(&format!("the under-defined bit {bit:#x} with no name"))),
    }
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
        let name = underdefined_name(bit);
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

/// The form of the `STATUS` line of a p node (`write_entry("STATUS", p, status)`, 0x33a2d0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum PStatusForm {
    /// `STATUS` with the long text of the public status and the short internal text in parentheses
    Long,
    /// `STATUS G_NOT_CONSISTENT (` with the internal text, then ` )` and a line end
    NotConsistent,
    /// No text: the flush of the end only (the jump at 0x33a409 to 0x33a3b8)
    NoLine,
}

/// The form of the `STATUS` line of a p node with the public status `status` and the typed value `version` of option
/// 10060: the statuses 6 to 8 (`cmp eax, 2` with `jbe` at 0x33a2ed on `status − 6`) give no line for a version that
/// is not 0 (`test eax, eax` with `jnz` at 0x33a409), and the short form for the version 0. O(1).
const fn p_status_form(status: i32, version: i32) -> PStatusForm {
    if status < 6 || status > 8 {
        PStatusForm::Long
    } else if version != 0 {
        PStatusForm::NoLine
    } else {
        PStatusForm::NotConsistent
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pgm seed 3128 (the debug transmit after slot 71): the p node with `G_NOT_CONSISTENT_UNKNOWN` (8) and
    /// option 10060 not 0 has no `STATUS` line in the original, thus `IS PNODE 1` follows the line
    /// `CLASS HELP_POINT_DATA`.
    #[test]
    fn a_not_consistent_p_node_with_a_version_has_no_status_line() {
        assert_eq!(p_status_form(8, 1), PStatusForm::NoLine);
        assert_eq!(p_status_form(6, 1), PStatusForm::NoLine);
        assert_eq!(p_status_form(7, 0), PStatusForm::NotConsistent);
        assert_eq!(p_status_form(5, 1), PStatusForm::Long);
        assert_eq!(p_status_form(9, 0), PStatusForm::Long);
        assert_eq!(p_status_form(-1, 1), PStatusForm::Long);
    }

    /// A callback with the result 0 gives the cached bound, where the original returns an unwritten stack double.
    #[test]
    fn an_inequality_callback_with_no_bound_gives_the_cached_bound() {
        assert_eq!(asked_bound(1, 2.5, -1.0), 2.5);
        assert_eq!(asked_bound(0, f64::NAN, -1.0), -1.0);
    }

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

    /// The states that `with_walk_state` gives to the main partition (state 3) and to a second partition (state 1)
    /// for `source`, and the state of the main partition after the walk.
    fn walk_states(source: Source) -> ((ApplyState, ApplyState), ApplyState) {
        use crate::system::test_app::TestApp;
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        let other = s
            .partitions
            .insert(crate::system::Partition::new(&mut s.g_lists, &mut s.d_lists));
        s.set_partition_apply_state(main, ApplyState(3));
        s.set_partition_apply_state(other, ApplyState(1));
        let mut out = Vec::new();
        let mut lines = Lines::new(&mut out, false);
        let mut seen = (ApplyState(-1), ApplyState(-1));
        let mut writer = Writer::new(&mut s, &mut lines, Vec::new(), Box2::UNSET, 0, source);
        writer.with_walk_state(|w| seen = (w.state_of(main), w.state_of(other)));
        drop(writer);
        (seen, s.partition_g2(main).apply_state)
    }

    #[test]
    fn the_query_gives_the_state_0_only_to_the_main_partition() {
        // `DCM2_apply_transforms` of `xmit_gnodes` writes the state 0 into the g2 globals of the main partition. A
        // node of a different partition reads its own g2 globals (api 1514).
        assert_eq!(
            walk_states(Source::Query),
            ((ApplyState(0), ApplyState(1)), ApplyState(3))
        );
        assert_eq!(
            walk_states(Source::Present),
            ((ApplyState(3), ApplyState(1)), ApplyState(3))
        );
    }
}
