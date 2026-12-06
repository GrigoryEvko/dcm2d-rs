//! The positions caches of the PGM: `DCM2_geometry_positions_cache` (manager globals +352) and
//! `DCM2_help_point_positions_cache` (manager globals +360).
//!
//! Slot 51 of the interface (`cache_geometry_positions(true, false)`, 0x8218e0) deletes the two caches and makes new
//! ones. Each geometry of the dimension lists gets an entry (`DCM2_geometry_positions_cache::cache_geometry_position`,
//! 0x586490) with the position of the geometry without the transform of slot 0, and the entry writes that position
//! back into the geometry. Each help object of an end of a d node gets an entry
//! (`DCM2_help_point_positions_cache::cache_help_point_position`, 0x6191c0). The slots 61 and 62
//! (`set_starting_positions`, 0x824a60 and 0x824d70) put each geometry and each help object back into the position of
//! its entry, and write the change into the transform slots 0 and 1.
//!
//! The entries keep the index of the geometry or of the help object, and the object keeps the index of its entry
//! (+384 of a geometry, +40 of a help object). An entry whose object does not point back to it has a null object:
//! the destructor of a geometry or of a help object writes null into its entry.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::transform::{Scale, Transform2d};
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The type bits of the nodes that are not geometries (0xA703800): `DCM2_g_node::cache_geometry_position` (0x823500)
/// gives no entry to them.
const NOT_GEOMETRY: u32 = 0x0A70_3800;

/// The position of a geometry in an entry of the geometry positions cache.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Position {
    /// A point (`DCM2_point_position_cache`, vtable 0xd95720)
    Point(Vec2),
    /// A line (`DCM2_line_position_cache`, vtable 0xd95670): the base point and the unit direction
    Line(Vec2, Vec2),
    /// A circle (`DCM2_circle_position_cache`, vtable 0xd955c0): the centre and the radius
    Circle(Vec2, f64),
    /// An ellipse (`DCM2_ellipse_position_cache`, vtable 0xd95510): the centre, the unit major direction, and the
    /// major and the minor radius
    Ellipse(Vec2, Vec2, f64, f64),
}

/// One entry of the geometry positions cache.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct GeometryEntry {
    /// The g node of the geometry (+40)
    pub g: Id<GNode>,
    /// The byte +49: 1 after the constructor and after `set_starting_position` with `DCM_UNDO_TO_INITIAL`
    pub initial: bool,
    /// The byte +50: the g node is a member of a set (`DCM2_g_node::my_set`)
    pub in_set: bool,
    /// The position without the transform of slot 0 (`store_from_fvalue`: point +168, line +168 and +184, circle
    /// +168 and +184, ellipse +168 thru +215)
    pub position: Position,
    /// The initial position (`store_from_fvalue(true)`: point +184, line +200, circle +192, ellipse +216)
    pub initial_position: Position,
    /// The value of the geometry with no transform at the time of the store (point +200, line +232, circle +216,
    /// ellipse +264)
    pub value: Position,
    /// The bit 2 of the circle word +264: the circle was inverted at the time of the store
    pub inverted: bool,
}

/// The position of a help object in an entry of the help point positions cache.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum HelpPosition {
    /// `DCM2_help_parameter_position_cache` (0x50 bytes, vtable 0xd963b0)
    Parameter {
        /// The position without the transform of slot 0 (+40)
        position: f64,
        /// The initial position (+48)
        initial: f64,
        /// The base parameter at the time of the store (+56)
        previous: f64,
        /// The current position (+64): `store_current_help_point_position` writes it
        current: f64,
        /// The parameter in the state of the store (+72)
        normal: f64,
    },
    /// `DCM2_help_vector_position_cache` (0x78 bytes, vtable 0xd96348)
    Vector {
        /// The position without the transform of slot 0 (+40)
        position: Vec2,
        /// The initial position (+56)
        initial: Vec2,
        /// The base vector at the time of the store (+72)
        previous: Vec2,
    },
}

/// One entry of the help point positions cache: the help object at the end `end` of the dimension data of the d node
/// `d` (`DCM2_v_node::dimension_data`, slot 320, which is the main data of each d node).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HelpEntry {
    /// The d node
    pub d: Id<DNode>,
    /// The end: 0 or 1
    pub end: usize,
    /// The cached position
    pub position: HelpPosition,
}

/// The two positions caches of the PGM.
#[derive(Clone, Debug, Default)]
pub struct Caches {
    /// The entries of the geometry positions cache, in the sequence of `D3U_new_list::append`
    pub geometry: Vec<GeometryEntry>,
    /// The entries of the help point positions cache, in the sequence of `AppendProtected`
    pub help: Vec<HelpEntry>,
}

/// Return the `u32` index of an entry.
fn index(n: usize) -> u32 {
    u32::try_from(n).expect("the positions caches of the PGM have fewer than 2^32 entries")
}

/// `DCM2_transform_2d::then_offset_1(a, tol)` (0xb18ac0) and `then_offset_2` for a transform with a scale of kind 0:
/// the offset plus `a`. O(1).
///
/// # Panics
///
/// For a scale of another kind.
fn then_offset(t: &mut Transform2d, second: bool, a: f64) {
    if !matches!(t.scale, Scale::Identity) {
        not_ported(
            "then_offset_1 of a transform with a scale (the slots 152, 128, and 208 of the scale)",
            0xb1_8ac0,
        );
    }
    if second {
        t.offset_2 += a;
    } else {
        t.offset_1 += a;
    }
}

/// `D3U_dir2::operator*` (0xb5b620): `a.x·b.y − a.y·b.x`.
fn cross(a: Vec2, b: Vec2) -> f64 {
    a.x * b.y - a.y * b.x
}

/// `D3U_dir2::operator%` (0xb5b5e0): `a.x·b.x + a.y·b.y`.
fn dot(a: Vec2, b: Vec2) -> f64 {
    a.x * b.x + a.y * b.y
}

impl<F: Application> System<F> {
    /// The geometry part of `DCM2_idimension_system::cache_geometry_positions(gpc, hpc, true)` (0x821400) on the
    /// partition `p`: `DCM2_g_node_list::cache_geometry_positions` (0x821360) on the unknown (+56), the level-1 (+64),
    /// the resolved (+72), the unresolved (+80), and the unresolvable list (+88). The members of a set come before
    /// the set. O(n) in the g nodes.
    pub(crate) fn cache_geometry_positions_of(&mut self, p: Id<Partition>, caches: &mut Caches) {
        let partition = &self.partitions[p];
        let lists = [
            Some(partition.unknown),
            partition.plan.level_1_list,
            Some(partition.resolved),
            Some(partition.unresolved),
            partition.plan.unresolvable,
        ];
        for list in lists.into_iter().flatten() {
            for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
                self.cache_geometry_position(g, caches);
            }
        }
    }

    /// `DCM2_g_node::cache_geometry_position(gpc)` (slot 320, 0x823500) of the g node `g`. O(1).
    ///
    /// A node with a type bit of 0xA703800 and a geometry with an entry get no entry. The point, the line, the circle
    /// (the types 2 and 12), and the ellipse get an entry of their class, with the byte +50 from `my_set`.
    ///
    /// # Panics
    ///
    /// For a set (the members and `DCM2_set_position_cache`), a variable g node (0x825020), a copy geometry
    /// (`DCM2_copy_geometry_position_cache`), a geometry with no cache of its own (a part child), and for the other
    /// types (the spline, the conic, the parametric, the patterns, and the offsets).
    fn cache_geometry_position(&mut self, g: Id<GNode>, caches: &mut Caches) {
        if self.g_nodes[g].app_set.is_some() {
            not_ported(
                "the cache of a set in cache_geometry_positions (DCM2_set_position_cache)",
                0x82_3500,
            );
        }
        if self.is_variable_g(g) {
            not_ported(
                "the cache of a variable g node in cache_geometry_positions \
                 (DCM2_variable_g_node::cache_geometry_position)",
                0x82_5020,
            );
        }
        let geometry = self.geometry(g);
        if geometry.type_bit & NOT_GEOMETRY != 0 || geometry.position_cache.is_some() {
            return;
        }
        if geometry.original.is_some() || geometry.frustum_reads {
            not_ported(
                "the cache of a copy geometry or of a part child in cache_geometry_positions \
                 (DCM2_copy_geometry_position_cache)",
                0x58_6490,
            );
        }
        let in_set = self.my_set(g).is_some();
        let kind = geometry.kind;
        let entry = match kind.0 {
            0 | 1 | 2 | 3 | 12 => self.new_geometry_entry(g, in_set),
            _ => not_ported(
                &format!(
                    "the geometry positions cache of the geometry type {} (cache_geometry_position)",
                    kind.0
                ),
                0x58_6490,
            ),
        };
        let n = index(caches.geometry.len());
        caches.geometry.push(entry);
        self.geometry_mut(g).position_cache = Some(n);
        self.initialise_geometry(g, entry.initial_position);
    }

    /// The value of the geometry of `g` with no transform: slot 400 (`point_value(false)`), the slots 408 and 416
    /// (`line_base_point(false)`, `line_direction(false, true)`), the slots 424 and 432 (`circle_centre(false)`,
    /// `circle_radius(false)`), or the slots 440 thru 464 of an ellipse (the direction normalised). O(1).
    fn untransformed_position(&self, g: Id<GNode>) -> Position {
        match self.cached_value(g) {
            Some(GeometryValue::Point { position }) => Position::Point(position),
            Some(GeometryValue::Line { point, direction }) => Position::Line(point, direction.normalised()),
            Some(GeometryValue::Circle { centre, radius }) => Position::Circle(centre, radius),
            Some(GeometryValue::Ellipse {
                centre,
                direction,
                major_radius,
                minor_radius,
            }) => Position::Ellipse(centre, direction.normalised(), major_radius, minor_radius),
            other => not_ported(
                &format!("the geometry positions cache of the value {other:?}"),
                0x58_6490,
            ),
        }
    }

    /// The constructor of the entry of `g` and its `store_from_fvalue(true)`: point 0x574f00, line 0x576780, circle
    /// 0x575ff0, ellipse 0x576ff0. O(1).
    ///
    /// Let T be a copy of the transform slot 0 of the geometry and I its inverse (`set_inverse(T, relative)`). The
    /// position is the value through I: a point with `apply(p, relative)`, the other types with `apply(p)`, the line
    /// direction with the rotation of I (`(d.y·s + d.x·c, d.y·c + d.x·(−s))`) and `D3U_dir2`, the ellipse direction
    /// with `apply_rotation` (`D3U_dir2::set_coord`), the circle radius plus the offset 1 of I, and the ellipse radii
    /// plus the offsets 1 and 2 of I. The initial position is the same position.
    fn new_geometry_entry(&self, g: Id<GNode>, in_set: bool) -> GeometryEntry {
        let geometry = self.geometry(g);
        let mut t = Transform2d::IDENTITY;
        t.copy_from(&geometry.slots.slots[0]);
        let relative = self.globals.resolutions.relative;
        let mut inverse = Transform2d::IDENTITY;
        let _ = inverse.set_inverse(&t, relative);
        let read = self.untransformed_position(g);
        // The value of a line keeps `D3U_dir2` of the direction of slot 416 (+248), and the ellipse turns `D3U_dir2` of
        // the direction of slot 448 (+280): each normalises the normalised direction again.
        let value = match read {
            Position::Line(p, d) => Position::Line(p, d.normalised()),
            Position::Ellipse(centre, d, major, minor) => Position::Ellipse(centre, d.normalised(), major, minor),
            other => other,
        };
        let position = match (read, value) {
            (Position::Point(p), _) => Position::Point(inverse.apply_with_tolerance(p, relative)),
            (Position::Line(p, d), _) => {
                let (c, s) = (inverse.c, inverse.s);
                let turned = Vec2::new(d.y * s + d.x * c, d.y * c + d.x * (-s));
                Position::Line(inverse.apply(p), turned.normalised())
            }
            (Position::Circle(centre, radius), _) => Position::Circle(inverse.apply(centre), radius + inverse.offset_1),
            (_, Position::Ellipse(centre, d, major, minor)) => {
                let (c, s) = (inverse.c, inverse.s);
                let turned = Vec2::new(c * d.x + s * d.y, c * d.y - s * d.x).normalised();
                Position::Ellipse(
                    inverse.apply(centre),
                    turned,
                    major + inverse.offset_1,
                    minor + inverse.offset_2,
                )
            }
            _ => unreachable!("the value of an ellipse is an ellipse"),
        };
        let inverted = matches!(value, Position::Circle(..)) && geometry.inversion_376 & 4 != 0;
        GeometryEntry {
            g,
            initial: true,
            in_set,
            position,
            initial_position: position,
            value,
            inverted,
        }
    }

    /// Write a position into the cached value of the geometry of `g`: `initialise_point` (0x5b0770),
    /// `initialise_line` (0x5d2000), `initialise_circle` (0x815190), or `initialise_ellipse` (0x43dfa0, which writes
    /// a radius only if the linear resolution is that radius or less). O(1).
    fn initialise_geometry(&mut self, g: Id<GNode>, position: Position) {
        let linear = self.globals.resolutions.linear;
        let geometry = self.geometry_mut(g);
        geometry.cached = Some(match (position, geometry.cached) {
            (Position::Point(position), _) => GeometryValue::Point { position },
            (Position::Line(point, direction), _) => GeometryValue::Line { point, direction },
            (Position::Circle(centre, radius), _) => GeometryValue::Circle { centre, radius },
            (
                Position::Ellipse(centre, direction, major, minor),
                Some(GeometryValue::Ellipse {
                    major_radius,
                    minor_radius,
                    ..
                }),
            ) => GeometryValue::Ellipse {
                centre,
                direction,
                major_radius: if linear <= major { major } else { major_radius },
                minor_radius: if linear <= minor { minor } else { minor_radius },
            },
            (Position::Ellipse(..), other) => {
                not_ported(&format!("initialise_ellipse of the value {other:?}"), 0x43_dfa0)
            }
        });
    }

    /// The help point part of `DCM2_idimension_system::cache_geometry_positions` (0x821400) on the partition `p`:
    /// `DCM2_d_node_list::cache_help_point_positions` (0x81ee00) on the dimension list (+104), the system dimension
    /// list (+144), and the dormant dimension list (+112, which the port does not have). Each end of the main
    /// dimension data with a help object and no entry gets an entry
    /// (`DCM2_help_point_positions_cache::cache_help_point_position`, 0x6191c0). O(n) in the d nodes.
    ///
    /// A help parameter: the entry gets `p − s0` (+40 and +48), `p` (+56), and `parameter(true)` (+72), with p the
    /// base parameter (`parameter(false)`) and s0 the parameter of slot 0. Then `initialise_value_param(p − s0)`
    /// writes the base parameter. A help vector: `store_from_fvalue(true)` (0x618a80) writes `v + (−s0)` (+40 and +56)
    /// and v (+72), with v the base vector, then `new_vector` writes `v + (−s0)` into the base vector.
    pub(crate) fn cache_help_point_positions_of(&mut self, p: Id<Partition>, caches: &mut Caches) {
        let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
        let nodes: Vec<_> = lists
            .into_iter()
            .flat_map(|list| crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list))
            .collect();
        for d in nodes {
            for end in 0..2 {
                self.cache_help_point_position(d, end, caches);
            }
        }
    }

    /// `DCM2_help_point::store_in_cache(hpc)` (0x61c460) of the help object at the end `end` of the d node `d`: with
    /// the caches of the PGM and no entry for the help object, a new entry. O(1).
    pub(crate) fn store_help_in_cache(&mut self, d: Id<DNode>, end: usize) {
        if let Some(mut caches) = self.pgm.positions.take() {
            self.cache_help_point_position(d, end, &mut caches);
            self.pgm.positions = Some(caches);
        }
    }

    /// `DCM2_help_point_positions_cache::cache_help_point_position(h, g2)` (0x6191c0) of the help object at the end
    /// `end` of the d node `d`, if it has one and it has no entry (+40). O(1).
    fn cache_help_point_position(&mut self, d: Id<DNode>, end: usize, caches: &mut Caches) {
        let state = self.globals.apply_state;
        let n = index(caches.help.len());
        let data = &mut self.d_nodes[d].data;
        let position = if let Some(e) = data.parameters[end].as_mut() {
            if e.help.cache.is_some() {
                return;
            }
            let h = &mut e.help;
            let base = h.base;
            let position = base - h.slots[0];
            let normal = h.parameter(state, true);
            h.base = position;
            h.cache = Some(n);
            HelpPosition::Parameter {
                position,
                initial: position,
                previous: base,
                current: 0.0,
                normal,
            }
        } else if let Some(e) = data.vectors[end].as_mut() {
            if e.cache.is_some() {
                return;
            }
            let base = e.help.base;
            let position = base + (-e.help.slots[0]);
            e.help.base = position;
            e.cache = Some(n);
            HelpPosition::Vector {
                position,
                initial: position,
                previous: base,
            }
        } else {
            return;
        };
        caches.help.push(HelpEntry { d, end, position });
    }

    /// The destructor of the two caches (0x619170, 0x5825f0): each object of an entry loses its link. O(n) in the
    /// entries.
    pub(crate) fn drop_positions_caches(&mut self, caches: &Caches) {
        for (i, entry) in caches.geometry.iter().enumerate() {
            if let Some(g) = self.geometry_of_entry(entry, i) {
                self.geometry_mut(g).position_cache = None;
            }
        }
        for (i, entry) in caches.help.iter().enumerate() {
            if self.help_of_entry(entry, i) {
                let data = &mut self.d_nodes[entry.d].data;
                if let Some(e) = data.parameters[entry.end].as_mut() {
                    e.help.cache = None;
                } else if let Some(e) = data.vectors[entry.end].as_mut() {
                    e.cache = None;
                }
            }
        }
    }

    /// The geometry of the entry `i` (+40), or `None` if the geometry is gone. O(1).
    fn geometry_of_entry(&self, entry: &GeometryEntry, i: usize) -> Option<Id<GNode>> {
        let node = self.g_nodes.get(entry.g)?;
        let geometry = self.geometries.get(node.geometry)?;
        (geometry.position_cache == Some(index(i))).then_some(entry.g)
    }

    /// `true` if the help object of the entry `i` (+24) exists. O(1).
    fn help_of_entry(&self, entry: &HelpEntry, i: usize) -> bool {
        let Some(node) = self.d_nodes.get(entry.d) else {
            return false;
        };
        let data = &node.data;
        let link = match (&data.parameters[entry.end], &data.vectors[entry.end]) {
            (Some(e), _) => e.help.cache,
            (None, Some(e)) => e.cache,
            (None, None) => None,
        };
        link == Some(index(i))
    }

    /// `DCM2_geometry_positions_cache::set_starting_positions(mode)` (0x582790) with `mode` for each entry, or
    /// `set_starting_positions()` (0x582820) with `None`: the mode of each entry is then 1 if bit 0 of the flag word
    /// +372 of its geometry (`undo_for_dynamic`) is clear. The entries with no geometry do nothing. The result is
    /// `true`. O(n) in the entries.
    pub(crate) fn set_geometry_starting_positions(&mut self, caches: &mut Caches, mode: Option<i32>) -> bool {
        for i in 0..caches.geometry.len() {
            let entry = caches.geometry[i];
            let Some(g) = self.geometry_of_entry(&entry, i) else {
                continue;
            };
            let mode = mode.unwrap_or_else(|| i32::from(self.geometry(g).flags_372 & 1 == 0));
            self.set_starting_position(g, &mut caches.geometry[i], mode);
        }
        true
    }

    /// `set_starting_position(mode)` of an entry (point 0x57e440, line 0x579210, circle 0x57a6d0, ellipse 0x579710)
    /// with `DCM_UNDO_TO_INITIAL` (0). O(1).
    ///
    /// The geometry gets the value of the store (`initialise_*`). Slot 1 of the geometry gets the transform from that
    /// value to the position (the slot 72 `transform(T, 1, null, true)` of the entry, for a point the translation
    /// only). Slot 0 gets the identity, the byte +49 becomes 1, and a circle clears bit 2 of +376
    /// (`set_current_inverted(false)`).
    ///
    /// The transform of slot 72, case 1: the translation from the value to the position, then for a line and an
    /// ellipse `then_rotate(position, cross, dot, linear, angular, relative)` with the cross and the dot product of the
    /// two directions, then for a circle and an ellipse the change of the radii (`then_offset_1`, `then_offset_2`).
    ///
    /// # Panics
    ///
    /// For `DCM_UNDO_TO_PREVIOUS` (1): `DCM2_transform_2d::pow` of slot 0 has no port.
    fn set_starting_position(&mut self, g: Id<GNode>, entry: &mut GeometryEntry, mode: i32) {
        if mode != 0 {
            not_ported(
                "set_starting_position of the geometry positions cache with DCM_UNDO_TO_PREVIOUS \
                 (DCM2_transform_2d::pow)",
                0x57_e440,
            );
        }
        let r = self.globals.resolutions;
        self.initialise_geometry(g, entry.value);
        let mut t = Transform2d::IDENTITY;
        match (entry.position, entry.value) {
            (Position::Point(p), Position::Point(v)) => t.set_translation(p - v),
            (Position::Line(p, d), Position::Line(v, e)) => {
                t.set_translation(p - v);
                t.then_rotate_composed(p, cross(d, e), dot(d, e), r.linear, r.angular, r.relative);
            }
            (Position::Circle(p, a), Position::Circle(v, b)) => {
                t.set_translation(p - v);
                then_offset(&mut t, false, a - b);
            }
            (Position::Ellipse(p, d, a1, a2), Position::Ellipse(v, e, b1, b2)) => {
                t.set_translation(p - v);
                t.then_rotate_composed(p, cross(d, e), dot(d, e), r.linear, r.angular, r.relative);
                then_offset(&mut t, false, a1 - b1);
                then_offset(&mut t, true, a2 - b2);
            }
            _ => unreachable!("an entry keeps the same kind of position"),
        }
        let geometry = self.geometry_mut(g);
        geometry.slots.slots[1].copy_from(&t);
        let mut identity = Transform2d::IDENTITY;
        identity.set_identity();
        geometry.slots.slots[0].copy_from(&identity);
        entry.initial = true;
        if matches!(entry.position, Position::Circle(..)) && geometry.type_bit & 0x404 != 0 {
            geometry.inversion_376 &= !4;
        }
    }

    /// `DCM2_help_point_positions_cache::set_starting_positions(mode)` (0x6193b0), or `set_starting_positions()`
    /// (0x619440) with `None`: the mode of each entry is then 1 if the byte +24 of its help object
    /// (`undo_for_dynamic`) is clear. The result is `true`. O(n) in the entries.
    ///
    /// A help parameter (0x6188a0): `initialise_value_param(+56)` writes the base parameter, slot 1 gets
    /// `+40 − +56`, and slot 0 gets `−(+40 − +56)` for a mode other than 0, else 0.0. A help vector (0x619050): the base
    /// vector gets +72, slot 1 gets `+40 − +72`, and slot 0 gets (0, 0) for the mode 0, else the negative of slot 1.
    pub(crate) fn set_help_starting_positions(&mut self, caches: &Caches, mode: Option<i32>) -> bool {
        for (i, entry) in caches.help.iter().enumerate() {
            if !self.help_of_entry(entry, i) {
                continue;
            }
            let data = &mut self.d_nodes[entry.d].data;
            match (
                entry.position,
                data.parameters[entry.end].as_mut(),
                data.vectors[entry.end].as_mut(),
            ) {
                (HelpPosition::Parameter { position, previous, .. }, Some(e), _) => {
                    let mode = mode.unwrap_or(i32::from(!e.help.undo_for_dynamic));
                    e.help.base = previous;
                    let v = position - previous;
                    e.help.slots[1] = v;
                    e.help.slots[0] = if mode != 0 { -v } else { 0.0 };
                }
                (HelpPosition::Vector { position, previous, .. }, None, Some(e)) => {
                    let mode = mode.unwrap_or(i32::from(!e.undo_for_dynamic));
                    e.help.base = previous;
                    let v = position - previous;
                    e.help.slots[1] = v;
                    e.help.slots[0] = if mode == 0 { Vec2::ZERO } else { -v };
                }
                _ => unreachable!("an entry keeps the kind of its help object"),
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_dir2_products_are_the_cross_and_the_dot_product() {
        let a = Vec2::new(1.0, 0.0);
        let b = Vec2::new(0.0, 1.0);
        assert_eq!(cross(a, b), 1.0);
        assert_eq!(dot(a, b), 0.0);
        let mut t = Transform2d::IDENTITY;
        then_offset(&mut t, false, 0.5);
        then_offset(&mut t, true, -0.25);
        assert_eq!((t.offset_1, t.offset_2), (0.5, -0.25));
    }
}
