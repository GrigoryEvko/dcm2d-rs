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
use crate::model::view::ApplyState;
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
    /// A spline (`DCM2_spline_position_cache`, 0x370 bytes, vtable 0xd95b40): the index of its control points in
    /// [`Caches::splines`]
    Spline(usize),
}

/// The control points of the entry of a spline (`DCM2_spline_position_cache`).
#[derive(Clone, PartialEq, Debug)]
pub struct SplineEntry {
    /// The byte +872: the transform of the entry is the rigid transform of the control points. A rigid spline and a
    /// spline that is not a regenerated parametric get the flag.
    pub rigid: bool,
    /// The control points without the transform of slot 0 (+168)
    pub position: Vec<Vec2>,
    /// The initial control points (+344)
    pub initial: Vec<Vec2>,
    /// The control points of the spline at the time of the store (+520)
    pub value: Vec<Vec2>,
    /// The current control points (+696): only `store_current_geometry_position` (0x5754f0) writes them, which the
    /// port does not call, thus the list is empty
    pub current: Vec<Vec2>,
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
        /// The normal position (+104): the constructor writes (0, 0), and `store_normal_help_point_position`
        /// (0x618bf0) writes the vector of the help object
        normal: Vec2,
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
    /// The control points of the spline entries ([`Position::Spline`])
    pub splines: Vec<SplineEntry>,
}

/// The `DCM_bs_rigidity` value `RIGID`: `DCM2_spline_g_node_data::rigid()` (0x2951c0) tests the node data +36 for 0.
const RIGID_SPLINE: i32 = 0;

/// The control points of a curve: `DCM2_spline::spline_control_point(i, false, b)` (0x5db040) in the apply state 0
/// gives (w·x / w, w·y / w) for a weight w > 0, else (0, 0). The point list +224 of a copy of the spline (its
/// `DCM2_spl_2d::init`, 0x9856d0) holds the same points. O(n) in the control points.
fn control_point_positions(curve: &crate::model::spline::BsCurve) -> Vec<Vec2> {
    curve
        .points
        .iter()
        .map(|&[x, y, w]| if w > 0.0 { Vec2::new(x / w, y / w) } else { Vec2::ZERO })
        .collect()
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

/// `DCM2_spline_position_cache::transform(T, 1, null, true)` (0x5874d0, slot 72) of the entry `s`: the transform
/// from the value of the entry to its position. O(1).
///
/// If the four point lists of the entry (+168, +344, +520, +696) do not have the same length, or the entry has no
/// flag +872, the transform is the identity (with the results 0 and 1, which the callers ignore). The list +696 of
/// the port is empty ([`SplineEntry::current`]), thus a spline with control points gets the identity.
///
/// # Panics
///
/// For a rigid entry with four lists of the same length: the rigid transform of the control points
/// (`stack_control_points` 0x587250 and `DCM2_scalably_rigid_geometry_analyser::calculate_scalably_rigid_transform`
/// 0x613690) has no port.
fn spline_entry_transform(s: &SplineEntry) -> Transform2d {
    let n = s.value.len();
    let same = n == s.initial.len() && s.position.len() == n && n == s.current.len();
    if same && s.rigid {
        not_ported(
            "the transform of a rigid spline entry with current control points \
             (calculate_scalably_rigid_transform of stack_control_points)",
            0x61_3690,
        );
    }
    let mut t = Transform2d::IDENTITY;
    t.set_identity();
    t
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
    /// types (the conic, the parametric, the patterns, and the offsets).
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
        self.assert_own_cache(g);
        if geometry.kind.0 == 5 {
            let rigid = self.spline(g).rigidity == RIGID_SPLINE || !self.a_regenerated_parametric(g, false);
            self.cache_spline_position(g, rigid, true, caches);
            return;
        }
        let in_set = self.my_set(g).is_some();
        self.new_cache_entry(g, in_set, caches);
    }

    /// `DCM2_geometry::store_in_cache()` (0x8251c0) of the geometry of `g`: with the geometry positions cache
    /// (manager globals +352), no refresh of `update_geometry_cache_for_PGM` (the byte +372), and no entry of the
    /// geometry (+384), `DCM2_geometry_positions_cache::cache_geometry_position(geometry, null, false)` (0x586490).
    /// O(1) for a point, a line, or a circle, O(n) in the control points of a spline.
    ///
    /// Different from slot 320 of the g node ([`Self::cache_geometry_position`]), the byte +50 of the entry stays 0,
    /// and a spline entry gets no flag +872.
    ///
    /// # Panics
    ///
    /// For the stops of the entry constructors.
    pub(crate) fn store_in_cache(&mut self, g: Id<GNode>) {
        if self.pgm.geometry_update || self.geometry(g).position_cache.is_some() {
            return;
        }
        let Some(mut caches) = self.pgm.positions.take() else {
            return;
        };
        self.assert_own_cache(g);
        if self.geometry(g).kind.0 == 5 {
            self.cache_spline_position(g, false, false, &mut caches);
        } else {
            self.new_cache_entry(g, false, &mut caches);
        }
        self.pgm.positions = Some(caches);
    }

    /// Stop for a geometry with no cache of its own in `cache_geometry_position` (0x586490): a copy geometry or a
    /// part child.
    ///
    /// # Panics
    ///
    /// For such a geometry: `DCM2_copy_geometry_position_cache` has no port.
    fn assert_own_cache(&self, g: Id<GNode>) {
        let geometry = self.geometry(g);
        if geometry.original.is_some() || geometry.frustum_reads {
            not_ported(
                "the cache of a copy geometry or of a part child in cache_geometry_positions \
                 (DCM2_copy_geometry_position_cache)",
                0x58_6490,
            );
        }
    }

    /// The entry of `g` for the types other than a spline in `cache_geometry_position` (0x586490): the point, the
    /// line, the circle (the types 2 and 12), and the ellipse get an entry of their class with the byte +50 `in_set`,
    /// and the entry writes its position into the geometry. O(1).
    ///
    /// # Panics
    ///
    /// For the other types (the conic, the parametric, the patterns, and the offsets).
    fn new_cache_entry(&mut self, g: Id<GNode>, in_set: bool, caches: &mut Caches) {
        let kind = self.geometry(g).kind;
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

    /// The spline case of `DCM2_g_node::cache_geometry_position` (0x823500) and the constructor
    /// `DCM2_spline_position_cache(g, rigid)` (0x5848f0). O(n) in the control points.
    ///
    /// The flag `rigid` of the entry (+872) is 1 for a rigid spline (`DCM2_spline_g_node_data::rigid`, the node data
    /// +36 is 0) and for a spline that is not a regenerated parametric (`a_regenerated_parametric(false)`). With the
    /// flag, the byte +50 of the entry is `my_set` or a type bit of 0x4000380, else only `my_set`. The constructor
    /// writes the bytes +48 and +49 (1), links the geometry to the entry (`set_cache_pointer`), calls
    /// `store_from_fvalue(true)` ([`Self::store_spline_from_fvalue`]), and writes the initial control points (+344)
    /// into the spline (`DCM2_spline::set_current_control_point_positions`, 0x8266a0).
    ///
    /// `store_in_cache` (0x8251c0) gives `rigid` = `false`, and the byte +50 stays 0 (only slot 320 writes it).
    fn cache_spline_position(&mut self, g: Id<GNode>, rigid: bool, slot_320: bool, caches: &mut Caches) {
        let in_set = slot_320 && (self.my_set(g).is_some() || (rigid && self.geometry(g).type_bit & 0x0400_0380 != 0));
        let k = caches.splines.len();
        let spline = self.store_spline_from_fvalue(g, rigid);
        let n = index(caches.geometry.len());
        caches.geometry.push(GeometryEntry {
            g,
            initial: true,
            in_set,
            position: Position::Spline(k),
            initial_position: Position::Spline(k),
            value: Position::Spline(k),
            inverted: false,
        });
        self.geometry_mut(g).position_cache = Some(n);
        self.set_current_control_point_positions(g, &spline.initial);
        caches.splines.push(spline);
    }

    /// `DCM2_spline_position_cache::store_from_fvalue(true)` (0x577ed0) of the spline `g` in a new entry with the
    /// flag `rigid` (+872). O(n) in the control points.
    ///
    /// With the flag: C is the list of the control points of the spline in the apply state 0
    /// (`get_current_control_point_positions`, thus with no transform). T is a copy of the transform slot 0 and I its
    /// inverse (`set_inverse(T, relative)`). The position (+168) and the initial position (+344) are C through I
    /// (`apply(p, relative)` of each point), and the value (+520) is C.
    ///
    /// With no flag: the value is the list of the control points of the "inter" copy of the spline
    /// (`get_previous_control_point_positions`, the point list +224 of the `DCM2_spl_2d` at +2104), and the position
    /// and the initial position are those of the "previous" copy (`get_initial_control_point_positions`, the
    /// `DCM2_spl_2d` at +2816).
    fn store_spline_from_fvalue(&self, g: Id<GNode>, rigid: bool) -> SplineEntry {
        let spline = self.spline(g);
        if !rigid {
            let initial = control_point_positions(&spline.previous);
            return SplineEntry {
                rigid,
                position: initial.clone(),
                initial,
                value: control_point_positions(&spline.inter),
                current: Vec::new(),
            };
        }
        let value = control_point_positions(&spline.curve);
        let mut t = Transform2d::IDENTITY;
        t.copy_from(&self.geometry(g).slots.slots[0]);
        let relative = self.globals.resolutions.relative;
        let mut inverse = Transform2d::IDENTITY;
        let _ = inverse.set_inverse(&t, relative);
        let position: Vec<Vec2> = value
            .iter()
            .map(|&p| inverse.apply_with_tolerance(p, relative))
            .collect();
        SplineEntry {
            rigid,
            initial: position.clone(),
            position,
            value,
            current: Vec::new(),
        }
    }

    /// `DCM2_spline::set_current_control_point_positions(points)` (0x8266a0): each control point i of the
    /// application curve (+520) gets the point i of `points` with its weight w (`DCM2_spl_2d::update_control_point`,
    /// 0x985eb0, writes (w·x, w·y, w)). O(n) in the control points.
    ///
    /// The original also writes the point i in the present apply state (`spline_control_point(i, false, true)`) into
    /// the point list +224 of the "computed" copy +3528 (`set_n_cp`, `set_cp`). That list only feeds a new curve in
    /// `update_bs2_curve`, which `set_cp` does not call, and the port does not keep it.
    fn set_current_control_point_positions(&mut self, g: Id<GNode>, points: &[Vec2]) {
        let curve = &mut self.spline_mut(g).curve;
        assert!(
            points.len() <= curve.points.len(),
            "set_current_control_point_positions (0x8266a0): the cache has more control points than the spline"
        );
        for (cp, p) in curve.points.iter_mut().zip(points) {
            let w = cp[2];
            *cp = [w * p.x, w * p.y, w];
        }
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
            (Position::Spline(_), _) => {
                unreachable!("a spline writes its control points with set_current_control_point_positions")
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
                normal: Vec2::ZERO,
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
            if let Position::Spline(k) = entry.position {
                caches.geometry[i].initial =
                    self.set_spline_starting_position(g, &caches.splines[k], mode, entry.initial);
            } else {
                self.set_starting_position(g, &mut caches.geometry[i], mode);
            }
        }
        true
    }

    /// `DCM2_spline_g_node_data::update_spline_internal_geometries_from_spline(true)` (0x8241d0) of the spline `g`.
    /// O(1) for a spline with no control g nodes and no interpolation conditions.
    ///
    /// Only the original of a split (slot 62) acts. The function reads three lists of control points: those of the
    /// "inter" copy, those of the "previous" copy, and the current ones in the present apply state. Each control g node
    /// for which slot 55 gives 1 gets the three points (the slots 205, 218, and 219 of its geometry), and each
    /// interpolation condition writes its measured vector into its dependent g node and its variables. With no control
    /// g node and no condition, nothing changes.
    ///
    /// # Panics
    ///
    /// For a spline with a control g node or an interpolation condition: these steps have no port.
    pub(crate) fn update_spline_internal_geometries_from_spline(&self, g: Id<GNode>) {
        if self.split_original(g) != g {
            return;
        }
        let spline = self.spline(g);
        if spline.control_nodes.iter().any(Option::is_some) || !spline.conditions.is_empty() {
            not_ported(
                "update_spline_internal_geometries_from_spline of a spline with control g nodes or interpolation \
                 conditions",
                0x82_41d0,
            );
        }
    }

    /// `DCM2_spline_position_cache::set_starting_position(mode)` (0x581a30) of the entry `s` of the spline `g`. The
    /// result is the new byte +49 of the entry (`initial` before the call). O(n) in the control points.
    ///
    /// The entry acts only if the spline has as many control points as the value of the entry, and no start shape
    /// (+512, which the port does not make). With `DCM_UNDO_TO_INITIAL` (0), a rigid entry writes the value into the
    /// control points, slot 1 gets the transform of the entry ([`spline_entry_transform`], case 1), and slot 0 the
    /// identity. An entry with no flag writes the position into the control points. The byte +49 becomes 1. With an
    /// other mode, the value goes into the control points and the byte +49 becomes 0.
    ///
    /// # Panics
    ///
    /// For a rigid entry with a mode other than 0: `DCM2_transform_2d::pow` of slot 1 has no port.
    fn set_spline_starting_position(&mut self, g: Id<GNode>, s: &SplineEntry, mode: i32, initial: bool) -> bool {
        if self.spline(g).curve.points.len() != s.value.len() {
            return initial;
        }
        if mode != 0 {
            self.set_current_control_point_positions(g, &s.value);
            if s.rigid {
                not_ported(
                    "set_starting_position of a rigid spline with DCM_UNDO_TO_PREVIOUS (DCM2_transform_2d::pow)",
                    0x58_1a30,
                );
            }
            return false;
        }
        if s.rigid {
            self.set_current_control_point_positions(g, &s.value);
            let t = spline_entry_transform(s);
            let geometry = self.geometry_mut(g);
            geometry.slots.slots[1].copy_from(&t);
            let mut identity = Transform2d::IDENTITY;
            identity.set_identity();
            geometry.slots.slots[0].copy_from(&identity);
        } else {
            self.set_current_control_point_positions(g, &s.position);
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

    /// `DCM2_help_point_positions_cache::store_normal_help_point_positions()` (0x619510): slot 9 of each entry with
    /// a help object. A help parameter (0x6187e0) keeps `parameter(true)` in the apply state 4 (+72). A help vector
    /// (0x618bf0) keeps `vector(true)` in the present apply state (+104). O(n) in the entries.
    pub(crate) fn store_normal_help_point_positions(&mut self) {
        let Some(mut caches) = self.pgm.positions.take() else {
            return;
        };
        let state = self.globals.apply_state;
        for i in 0..caches.help.len() {
            if !self.help_of_entry(&caches.help[i], i) {
                continue;
            }
            let entry = &mut caches.help[i];
            let data = &self.d_nodes[entry.d].data;
            match (
                &mut entry.position,
                &data.parameters[entry.end],
                &data.vectors[entry.end],
            ) {
                (HelpPosition::Parameter { normal, .. }, Some(e), _) => *normal = e.help.parameter(ApplyState(4), true),
                (HelpPosition::Vector { normal, .. }, None, Some(e)) => *normal = e.vector(state, true),
                _ => unreachable!("an entry keeps the kind of its help object"),
            }
        }
        self.pgm.positions = Some(caches);
    }

    /// `DCM2_help_point_positions_cache::transform_help_points_to_normal_positions()` (0x619590): slot 10 of each
    /// entry with a help object, in the apply state 4. A help parameter (0x618c60) gets `set_value(+72)` (slot 30),
    /// and a help vector (0x618b80) `set_value(+104)` (slot 29). O(n) in the entries.
    pub(crate) fn transform_help_points_to_normal_positions(&mut self) {
        let Some(caches) = self.pgm.positions.take() else {
            return;
        };
        let state = ApplyState(4);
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
                (HelpPosition::Parameter { normal, .. }, Some(e), _) => e.help.set_value(state, normal),
                (HelpPosition::Vector { normal, .. }, None, Some(e)) => e.set_value(state, normal),
                _ => unreachable!("an entry keeps the kind of its help object"),
            }
        }
        self.pgm.positions = Some(caches);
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

    #[test]
    fn a_spline_entry_reads_the_unweighted_control_points_and_gives_the_identity() {
        let curve =
            crate::model::spline::BsCurve::new(1, vec![0.0, 0.0, 1.0, 1.0], vec![[2.0, 4.0, 2.0], [1.0, 1.0, 0.0]]);
        let points = control_point_positions(&curve);
        assert_eq!(points, [Vec2::new(1.0, 2.0), Vec2::ZERO]);
        let entry = SplineEntry {
            rigid: true,
            position: points.clone(),
            initial: points.clone(),
            value: points,
            current: Vec::new(),
        };
        let mut identity = Transform2d::IDENTITY;
        identity.set_identity();
        assert_eq!(spline_entry_transform(&entry), identity);
    }
}
