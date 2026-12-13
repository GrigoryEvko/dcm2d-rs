//! The positions caches of the PGM: `DCM2_geometry_positions_cache` (manager globals +352) and
//! `DCM2_help_point_positions_cache` (manager globals +360).
//!
//! Slot 51 of the interface (`cache_geometry_positions(true, false)`, 0x8218e0) deletes the two caches and makes new
//! ones. Each geometry of the dimension lists gets an entry (`DCM2_geometry_positions_cache::cache_geometry_position`,
//! 0x586490) with the position of the geometry without the transform of slot 0, and the entry writes that position
//! back into the geometry. A set g node gets a set entry (`DCM2_set_position_cache`) after the entries of its
//! members, and a copy geometry gets a copy entry (`DCM2_copy_geometry_position_cache`) with the transforms of its
//! slots. Each help object of an end of a d node gets an entry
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
    /// A set or a scalable set (`DCM2_set_position_cache`, 0x5e0 bytes, vtable 0xd95e00): the index of its data in
    /// [`Caches::sets`]
    Set(usize),
    /// A copy geometry (`DCM2_copy_geometry_position_cache`, 0x118 bytes, vtable 0xd95f60): the transform slots 0
    /// (+224) and 1 (+168) of the copy at the time of the store. Its `set_starting_position` (0x570480) and its
    /// `update_geometry_transforms_from_cache` (0x570470) do nothing.
    Copy {
        /// The transform slot 0 (+224)
        slot_0: Transform2d,
        /// The transform slot 1 (+168)
        slot_1: Transform2d,
    },
}

/// The data of the entry of a set (`DCM2_set_position_cache`, the types 7 and 10).
#[derive(Clone, PartialEq, Debug)]
pub struct SetEntry {
    /// The geometries of the stack +1192, from the index 0, as their g nodes: the sequence of the member walk of slot
    /// 320 (refer to `set_entry_geometries`)
    pub members: Vec<Id<GNode>>,
    /// The inverse of the transform slot 0 of the set at the time of the store (+1224, `store_from_fvalue`)
    pub position: Transform2d,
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
    /// The byte +48: 1 after the constructor (0x582ea0) and after `mark_all_as_solved` (0x5828c0). Slot 75
    /// (`set_not_solved_cache_flags`) writes 0 for a geometry that has no good solved status.
    pub solved: bool,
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
    /// The current position that `store_current_geometry_position` (slot 5) keeps (refer to [`StoredCurrent`]).
    /// `None` for the values of the constructors (for example 0x583b20 of a point: (0, 0) and two identities).
    pub current: Option<StoredCurrent>,
}

/// The current position that slot 5 of an entry (`store_current_geometry_position(mg, g2)`) keeps, and that slot 8
/// (`place_geometry_in_current_position(g2)`) puts back: point 0x574da0, line 0x576f00, circle 0x577660, ellipse
/// 0x577c60, spline 0x5754f0, and set 0x570b10.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct StoredCurrent {
    /// The value of the geometry with no transform: a point (+216), a line (+264 and +280, the direction of slot 416
    /// as a `D3U_dir2`), a circle (+240 and +256), or an ellipse (+312 thru +359). `None` for a spline, whose control
    /// points go into [`SplineEntry::current`], and for a set
    pub value: Option<Position>,
    /// The transform slot 1 (+56 of the entries, +1392 of a set entry)
    pub slot_1: Transform2d,
    /// The transform of the slot of the state at the time of the store (+112 of the entries, +1448 of a set entry)
    pub state: Transform2d,
    /// The bit 4 of the circle word +264: the circle was inverted at the time of the store (`DCM2_geometry::inverted`)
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
        /// The current position (+88): the constructor writes (0, 0), and `store_current_help_point_position`
        /// (0x6186b0) writes the vector of the help object
        current: Vec2,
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
    /// The byte +32: 1 after the constructors (0x619780 and 0x619700) and after `mark_all_as_solved` (0x6194d0). Slot
    /// 75 (`set_not_solved_cache_flags`) writes 0 for a help object of a d node that has no good solved status.
    pub solved: bool,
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
    /// The data of the set entries ([`Position::Set`])
    pub sets: Vec<SetEntry>,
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

/// The current position that `store_current_geometry_position(mg, g2)` (slot 5 of an entry) keeps for one geometry,
/// and that `place_geometry_in_current_position(g2)` (slot 8) puts back.
#[derive(Clone, Debug)]
pub(crate) struct CurrentPosition {
    /// The g node of the geometry
    g: Id<GNode>,
    /// The transform slot 1 (+1392 of a set entry, +56 of the other entries)
    slot_1: Transform2d,
    /// The transform slot of the state ([`current_slot`]) and its copy (+1448 of a set entry, +112 of the others)
    state: (usize, Transform2d),
    /// The control points of a spline in the apply state 0 (`get_current_control_point_positions`, +696)
    points: Option<Vec<Vec2>>,
}

/// The transform slot of the state that the current position of an entry keeps: 2 for the states that use slot 2
/// (`CSWTCH_368`, the table of [`ApplyState::slot`]), 3 for the states 7 thru 9. A set entry gives 0 for each other
/// state. The other entries give 4 for the state 11, 3 for the state 10, and 0 for each other state (also 3). O(1).
fn current_slot(state: ApplyState, set: bool) -> usize {
    let s = state.0;
    if state.slot() == 2 {
        2
    } else if (7..=9).contains(&s) || (!set && s == 10) {
        3
    } else if !set && s == 11 {
        4
    } else {
        0
    }
}

/// The apply state of the readers of slot 72 of an entry for the transform id of the state `state` (the id of
/// [`current_slot`] with no set, `CSWTCH_368` in 0x57bc70): the id 2 reads in the state 5, 3 in the state 7, 4 in the
/// state 11, and 0 in the state 4. O(1).
fn transform_id_state(state: ApplyState) -> ApplyState {
    ApplyState(match current_slot(state, false) {
        2 => 5,
        3 => 7,
        4 => 11,
        _ => 4,
    })
}

impl<F: Application> System<F> {
    /// The entry of the original of the copy geometry of `g`: slot 1416 of the geometry (+392) and the entry of that
    /// geometry (+384). `None` for a geometry that is not a copy or an original with no entry. O(1).
    fn original_entry(&self, g: Id<GNode>) -> Option<GeometryEntry> {
        let original = self.geometry(g).original?;
        let n = self.geometries[original].position_cache?;
        self.pgm.positions.as_ref()?.geometry.get(n as usize).copied()
    }

    /// `store_current_geometry_position(mg, g2)` (slot 5) of the entry of the geometry of `g`: a set entry
    /// (`DCM2_set_position_cache`, 0x570b10, with `set`) or a spline entry (`DCM2_spline_position_cache`, 0x5754f0).
    /// The entry keeps the transform slot 1 and the slot of the state ([`current_slot`]). A spline entry first keeps
    /// its control points in the apply state 0 (`DCM2_spline::get_current_control_point_positions`, 0x826610) in its
    /// current control points (+696). A set entry then calls slot 25 of the geometry (`delete_rigid`, 0x5b0ae0). O(n)
    /// in the control points.
    ///
    /// # Panics
    ///
    /// For the entries of the other types: the point and the line entries (0x574da0 and 0x576f00) keep the value of
    /// the geometry, and their `place_geometry_in_current_position` calls `initialise_for_resolve` (0x5b1bb0), which
    /// writes the identity into the other transform slots.
    pub(crate) fn store_current_geometry_position(&mut self, g: Id<GNode>, set: bool) -> CurrentPosition {
        let points = if set {
            None
        } else {
            if self.geometry(g).kind.0 != 5 {
                not_ported(
                    &format!(
                        "store_current_geometry_position of the entry of a member of the type {} in \
                         write_derivative_for_rim_set",
                        self.geometry(g).kind.0
                    ),
                    0x57_4da0,
                );
            }
            let points = control_point_positions(&self.spline(g).curve);
            let entry = self.geometry(g).position_cache;
            if let (Some(caches), Some(n)) = (self.pgm.positions.as_mut(), entry)
                && let Some(GeometryEntry {
                    position: Position::Spline(k),
                    ..
                }) = caches.geometry.get(n as usize)
            {
                let k = *k;
                caches.splines[k].current.clone_from(&points);
            }
            Some(points)
        };
        let k = current_slot(self.globals.apply_state, set);
        let geometry = self.geometry_mut(g);
        let slots = &geometry.slots;
        let saved = CurrentPosition {
            g,
            slot_1: slots.slots[1],
            state: (k, slots.slots[k]),
            points,
        };
        if set {
            geometry.slots.rigid = None;
            geometry.slots.rigid_copy = None;
        }
        saved
    }

    /// `place_geometry_in_current_position(g2)` (slot 8) of the entry that `saved` comes from (0x570be0 for a set,
    /// 0x574900 for a spline): `set_transform` of the slot 1 and of the slot of the state. A set entry then calls slot
    /// 25 of the geometry (`delete_rigid`). A spline entry then writes its current control points into the spline
    /// (`DCM2_spline::set_current_control_point_positions`, 0x8266a0). O(n) in the control points.
    pub(crate) fn place_geometry_in_current_position(&mut self, saved: &CurrentPosition) {
        let geometry = self.geometry_mut(saved.g);
        geometry.slots.slots[1] = saved.slot_1;
        geometry.slots.slots[saved.state.0] = saved.state.1;
        match &saved.points {
            None => {
                geometry.slots.rigid = None;
                geometry.slots.rigid_copy = None;
            }
            Some(points) => self.set_current_control_point_positions(saved.g, points),
        }
    }

    /// The geometry part of `DCM2_idimension_system::cache_geometry_positions(gpc, hpc, true)` (0x821400) on the
    /// partition `p`: `DCM2_g_node_list::cache_geometry_positions` (0x821360) on the unknown (+56), the level-1 (+64),
    /// the resolved (+72), the unresolved (+80), and the unresolvable list (+88). O(n) in the g nodes.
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
            self.cache_geometry_positions_of_list(list, caches);
        }
    }

    /// `DCM2_g_node_list::cache_geometry_positions(gpc)` (0x821360) of the list `list`, from the head. O(n) in the
    /// nodes, the members of the sets, and the nodes of the dependee solvers.
    ///
    /// Each node g first gives the member list of a set (slot 26) to the same walk, then the list of its dependee
    /// solver (+368, its list +16). Then g gets slot 320 ([`Self::cache_geometry_position`]). Thus the members of a
    /// set get their entries before the set.
    fn cache_geometry_positions_of_list(&mut self, list: Id<crate::model::list::NodeList<GNode>>, caches: &mut Caches) {
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.cache_geometry_positions_of_list(members, caches);
            }
            if let Some(id) = self.g_nodes[g].dependee_solver {
                self.cache_geometry_positions_of_list(self.dependee_solvers[id].nodes, caches);
            }
            self.cache_geometry_position(g, caches);
        }
    }

    /// `DCM2_g_node::cache_geometry_position(gpc)` (slot 320, 0x823500) of the g node `g`. O(1), and O(n) in the
    /// members of a set.
    ///
    /// A node with a type bit of 0xA703800 and a geometry with an entry get no entry. A set g node (slot 26 gives its
    /// member list) gets the entry of the set ([`Self::cache_set_position`]) with the geometries of the member walk
    /// ([`Self::set_entry_geometries`]). The point, the line, the circle (the types 2 and 12), and the ellipse get an
    /// entry of their class, with the byte +50 from `my_set`.
    ///
    /// # Panics
    ///
    /// For a variable g node (0x825020), a copy geometry (`DCM2_copy_geometry_position_cache`), a geometry with no
    /// cache of its own (a part child), and for the other types (the conic, the parametric, the patterns, and the
    /// offsets).
    pub(crate) fn cache_geometry_position(&mut self, g: Id<GNode>, caches: &mut Caches) {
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
        if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
            let geometries = self.set_entry_geometries(members);
            self.cache_set_position(g, geometries, caches);
            return;
        }
        if geometry.original.is_some() {
            // The copy entry gets the byte +50 of the type path of slot 320: the types 4 thru 6 with the flag `a3`
            // (refer to `cache_spline_position`) also test the type bits 0x4000380.
            let kind = geometry.kind.0;
            let flag = match kind {
                4 => !self.a_regenerated_parametric(g, false),
                5 => self.spline(g).rigidity == RIGID_SPLINE || !self.a_regenerated_parametric(g, false),
                6 => self.conic(g).rigidity == RIGID_SPLINE || !self.a_regenerated_parametric(g, false),
                _ => false,
            };
            let in_set = self.my_set(g).is_some() || (flag && self.geometry(g).type_bit & 0x0400_0380 != 0);
            self.new_copy_entry(g, in_set, caches);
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

    /// `DCM2_copy_geometry_position_cache(geometry)` (0x5862e0) of the copy geometry of `g`, with the byte +50
    /// `in_set`: the bytes +48 and +49 are 1, the geometry links to the entry, and the entry keeps copies of the
    /// transform slots 0 (+224) and 1 (+168) of the geometry (`DCM2_geometry::transform`). O(1).
    fn new_copy_entry(&mut self, g: Id<GNode>, in_set: bool, caches: &mut Caches) {
        let slots = &self.geometry(g).slots.slots;
        let (mut slot_0, mut slot_1) = (Transform2d::IDENTITY, Transform2d::IDENTITY);
        slot_0.copy_from(&slots[0]);
        slot_1.copy_from(&slots[1]);
        let position = Position::Copy { slot_0, slot_1 };
        let n = index(caches.geometry.len());
        caches.geometry.push(GeometryEntry {
            g,
            solved: true,
            initial: true,
            in_set,
            position,
            initial_position: position,
            value: position,
            inverted: false,
            current: None,
        });
        self.geometry_mut(g).position_cache = Some(n);
    }

    /// The member walk of slot 320 of a set g node (0x823500, the decompiled lines 96 thru 316) on the member list
    /// `members`, from the head: the geometries of the stack of the set entry, in the sequence of the pushes. O(n) in
    /// the members and their dependees.
    ///
    /// A member with a type bit of 0xA703800 is passed. A regenerated parametric (`a_regenerated_parametric(false)`)
    /// gives its dependees (`stack_all_dependees(false)`, 0x5f6590, walked from the index 0, thus from the top) in
    /// place of itself. Each other member gives itself. A `DCM2_flag` keeps each node one time.
    ///
    /// The walk pushes the geometries onto a stack, and the constructor of the entry (0x585be0) walks that stack from
    /// the index 0 and pushes each geometry onto its own stack (+1192). Thus the stack of the entry, from the index 0,
    /// has the geometries in the sequence of the walk.
    fn set_entry_geometries(&self, members: Id<crate::model::list::NodeList<GNode>>) -> Vec<Id<GNode>> {
        let mut flagged = std::collections::HashSet::new();
        let mut out = Vec::new();
        for m in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, members) {
            if self.geometry(m).type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            if self.a_regenerated_parametric(m, false) {
                for &x in self.ctf_stack_all_dependees(m).iter().rev() {
                    if flagged.insert(x) {
                        out.push(x);
                    }
                }
            } else if flagged.insert(m) {
                out.push(m);
            }
        }
        out
    }

    /// `DCM2_geometry_positions_cache::cache_geometry_position(set, stack, false)` (0x586490) of the set `g` with
    /// the geometries `members` of the member walk. O(n) in the members.
    ///
    /// A set or a scalable set (the types 10 and 7) gets `DCM2_set_position_cache(geometry, stack)` (0x585be0): the
    /// bytes +48 and +49 are 1 and +50 is 0, the geometry links to the entry, and the entry keeps the original (slot
    /// 177) of each geometry of the stack. Then `store_from_fvalue(true)` (0x5744d0): with T a copy of the transform
    /// slot 0 of the set, +1224 gets `set_inverse(T, E)`, the transforms +1280 and +1336 get the identity (no reader
    /// in the port), and the set gets slot 25 (`delete_rigid`, 0x5b0ae0). A geometry of another type gets no entry.
    ///
    /// # Panics
    ///
    /// For a set whose geometry is a copy, for a member geometry that is a copy (its original is another geometry),
    /// and for the uni- and the bi-scalable sets (the types 8 and 9, `DCM2_ani_scalable_set_position_cache`).
    fn cache_set_position(&mut self, g: Id<GNode>, members: Vec<Id<GNode>>, caches: &mut Caches) {
        self.assert_own_cache(g);
        match self.geometry(g).kind.0 {
            7 | 10 => {}
            8 | 9 => not_ported(
                "the cache of a uni- or a bi-scalable set in cache_geometry_positions \
                 (DCM2_ani_scalable_set_position_cache)",
                0x58_60c0,
            ),
            _ => return,
        }
        if members.iter().any(|&m| self.geometry(m).original.is_some()) {
            not_ported(
                "the entry of a set with a copy geometry in its stack (slot 177 of the member, \
                 DCM2_set_position_cache)",
                0x58_5be0,
            );
        }
        let relative = self.globals.resolutions.relative;
        let mut t = Transform2d::IDENTITY;
        t.copy_from(&self.geometry(g).slots.slots[0]);
        let mut position = Transform2d::IDENTITY;
        let _ = position.set_inverse(&t, relative);
        let k = caches.sets.len();
        let n = index(caches.geometry.len());
        caches.geometry.push(GeometryEntry {
            g,
            solved: true,
            initial: true,
            in_set: false,
            position: Position::Set(k),
            initial_position: Position::Set(k),
            value: Position::Set(k),
            inverted: false,
            current: None,
        });
        caches.sets.push(SetEntry { members, position });
        let geometry = self.geometry_mut(g);
        geometry.position_cache = Some(n);
        geometry.slots.rigid = None;
        geometry.slots.rigid_copy = None;
    }

    /// `DCM2_set_position_cache::set_starting_position(mode)` (0x577d80) of the entry `s` of the set `g`. The result
    /// is the new byte +49 of the entry. O(1).
    ///
    /// A mode other than 0 calls slot 24 of the set (`initialise_for_resolve`, 0x5b1bb0: `set_identity` of each of
    /// the five transform slots, which keeps the kind of each scale), and the byte +49 becomes 0. The mode 0
    /// (`DCM_UNDO_TO_INITIAL`) writes the identity into the slots 1 and 2 and the transform +1224 into slot 0, and the
    /// byte +49 becomes 1. Then slot 25 (`delete_rigid`).
    fn set_set_starting_position(&mut self, g: Id<GNode>, s: &SetEntry, mode: i32) -> bool {
        let geometry = self.geometry_mut(g);
        let initial = if mode != 0 {
            for t in &mut geometry.slots.slots {
                t.set_identity();
            }
            false
        } else {
            let mut identity = Transform2d::IDENTITY;
            identity.set_identity();
            geometry.slots.slots[1].copy_from(&identity);
            geometry.slots.slots[2].copy_from(&identity);
            geometry.slots.slots[0].copy_from(&s.position);
            true
        };
        geometry.slots.rigid = None;
        geometry.slots.rigid_copy = None;
        initial
    }

    /// `DCM2_set_position_cache::update_geometry_transforms_from_cache(true, false)` (0x57f9e0) of the entry `s` of
    /// the set `g`. The result is `false` for a failure. O(n) in the geometries of the entry.
    ///
    /// 1. The geometries of the stack +1192 without the flag 4 (bit 4 of +372), from the index 0, go onto a stack. An
    ///    entry with no geometry, or with no geometry without the flag, gives `true` and no change.
    /// 2. A `DCM2_scalably_rigid_geometry_analyser` of that stack ([`ScalablyRigidAnalyser`]) gives T1
    ///    (`calculate_scalably_rigid_transform(1)`) and, for the argument `a1`, T0 (`calculate(0)`). A failure, or
    ///    a set of the type 10 with a scaled transform (the output flag of the calculation), gives `false` and no
    ///    change. The argument `a2` is `false`: no slot 2.
    /// 3. A set of the type 10 resets the scales of T1 and T0 (slot 2 of the scale, `set_identity`).
    /// 4. The transform slot 1 of the set gets T1, and the slot 0 gets T0.
    /// 5. A set of the type 10: each geometry of the stack (all, from the index 0) of the types 4 thru 6 with no
    ///    start shape (slot 133) gets slot 150 (`set_from_inter`), and its slots 1 and 0 get T1 and T0.
    ///
    /// # Panics
    ///
    /// As [`ScalablyRigidAnalyser::new`] and [`ScalablyRigidAnalyser::calculate`], and for `set_from_inter` of a
    /// parametric or a conic in a set of the type 10.
    fn update_set_entry(&mut self, g: Id<GNode>, s: &SetEntry) -> bool {
        use crate::construct::scalably_rigid::{Resolutions, ScalablyRigidAnalyser};
        let items: Vec<Id<GNode>> = s
            .members
            .iter()
            .copied()
            .filter(|&m| self.geometry(m).flags_372 & 0x10 == 0)
            .collect();
        if items.is_empty() {
            return true;
        }
        let rigid = self.geometry(g).kind.0 == 10;
        let r = self.globals.resolutions;
        let res = Resolutions {
            linear: r.linear,
            angular: r.angular,
            epsilon: r.relative,
            accuracy: self.globals.linear_accuracy,
        };
        let state = self.globals.apply_state;
        let transforms = {
            let geometries = items.iter().map(|&m| (self.bond_geometry(m), false)).collect();
            let analyser = ScalablyRigidAnalyser::new(geometries, res, state);
            let (ok_1, t1, scaled_1) = analyser.calculate_with_scale_flag(1);
            if ok_1 && !(rigid && scaled_1) {
                let (ok_0, t0, scaled_0) = analyser.calculate_with_scale_flag(0);
                (ok_0 && !(rigid && scaled_0)).then_some((t1, t0))
            } else {
                None
            }
        };
        let Some((mut t1, mut t0)) = transforms else {
            return false;
        };
        if rigid {
            t1.scale.set_identity();
            t0.scale.set_identity();
        }
        let slots = &mut self.geometry_mut(g).slots.slots;
        slots[1].copy_from(&t1);
        slots[0].copy_from(&t0);
        if rigid {
            for &m in &s.members {
                match self.geometry(m).kind.0 {
                    5 => {
                        let spline = self.spline_mut(m);
                        spline.curve = spline.inter.clone();
                    }
                    4 | 6 => not_ported(
                        "set_from_inter (slot 150) of a parametric or a conic in a set of the type 10 \
                         (DCM2_set_position_cache::update_geometry_transforms_from_cache)",
                        0x57_f9e0,
                    ),
                    _ => continue,
                }
                let slots = &mut self.geometry_mut(m).slots.slots;
                slots[1].copy_from(&t1);
                slots[0].copy_from(&t0);
            }
        }
        true
    }

    /// `DCM2_geometry::store_in_cache()` (0x8251c0) of the geometry of `g`: with the geometry positions cache
    /// (manager globals +352), no refresh of `update_geometry_cache_for_PGM` (the byte +372), and no entry of the
    /// geometry (+384), `DCM2_geometry_positions_cache::cache_geometry_position(geometry, null, false)` (0x586490).
    /// O(1) for a point, a line, or a circle, O(n) in the control points of a spline.
    ///
    /// Different from slot 320 of the g node ([`Self::cache_geometry_position`]), the byte +50 of the entry stays 0,
    /// and a spline entry gets no flag +872. A copy geometry gets a copy entry ([`Position::Copy`]).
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
        if self.geometry(g).original.is_some() {
            self.new_copy_entry(g, false, &mut caches);
        } else {
            self.assert_own_cache(g);
            if self.geometry(g).kind.0 == 5 {
                self.cache_spline_position(g, false, false, &mut caches);
            } else {
                self.new_cache_entry(g, false, &mut caches);
            }
        }
        self.pgm.positions = Some(caches);
    }

    /// Stop for a geometry with no cache of its own in `cache_geometry_position` (0x586490): a part child, whose
    /// entry reads the application, or a copy geometry where the caller has no copy entry.
    ///
    /// # Panics
    ///
    /// For such a geometry.
    fn assert_own_cache(&self, g: Id<GNode>) {
        let geometry = self.geometry(g);
        if geometry.original.is_some() || geometry.frustum_reads {
            not_ported(
                "the cache of a part child in cache_geometry_positions (the entry reads the application through the \
                 geometry with no cache)",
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
            solved: true,
            initial: true,
            in_set,
            position: Position::Spline(k),
            initial_position: Position::Spline(k),
            value: Position::Spline(k),
            inverted: false,
            current: None,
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
            solved: true,
            initial: true,
            in_set,
            position,
            initial_position: position,
            value,
            inverted,
            current: None,
        }
    }

    /// The value of the geometry of `g` that an entry keeps: [`Self::untransformed_position`], with the direction of
    /// a line (slot 416) and of an ellipse (slot 448) as a `D3U_dir2`, which normalises the normalised direction
    /// again. O(1).
    fn stored_value(&self, g: Id<GNode>) -> Position {
        match self.untransformed_position(g) {
            Position::Line(p, d) => Position::Line(p, d.normalised()),
            Position::Ellipse(centre, d, major, minor) => Position::Ellipse(centre, d.normalised(), major, minor),
            other => other,
        }
    }

    /// `store_current_geometry_position(mg, g2)` (slot 5) of the entry `n` of the geometry of `g`. The result is
    /// `true`. O(1), and O(n) in the control points of a spline.
    ///
    /// - A point (0x574da0), a line (0x576f00), a circle (0x577660), or an ellipse (0x577c60) entry keeps the value
    ///   of the geometry with no transform ([`Self::stored_value`]), the transform slot 1, and the slot of the state
    ///   ([`current_slot`] of an entry that is not a set). A circle entry also keeps its inversion (bit 4 of +264
    ///   from `DCM2_geometry::inverted`).
    /// - A spline entry (0x5754f0) keeps the control points in the apply state 0
    ///   (`get_current_control_point_positions`) in [`SplineEntry::current`], and the two transforms.
    /// - A set entry (0x570b10) keeps the transform slot 1 (+1392) and the slot of the state for a set (+1448), then
    ///   the set gets slot 25 (`delete_rigid`).
    /// - The entry of a copy geometry (0x570ad0) keeps copies of the transform slots 0 and 1 of the geometry.
    ///
    /// # Panics
    ///
    /// With no entry `n`.
    pub(crate) fn store_current_entry(&mut self, g: Id<GNode>, n: u32) -> bool {
        let Some(entry) = self
            .pgm
            .positions
            .as_ref()
            .and_then(|c| c.geometry.get(n as usize))
            .copied()
        else {
            not_ported("store_current_geometry_position with no entry", 0x57_4da0);
        };
        let state = self.globals.apply_state;
        let set = matches!(entry.position, Position::Set(_));
        let slots = self.geometry(g).slots.slots;
        if let Position::Copy { .. } = entry.position {
            let mut slot_0 = Transform2d::IDENTITY;
            let mut slot_1 = Transform2d::IDENTITY;
            slot_0.copy_from(&slots[0]);
            slot_1.copy_from(&slots[1]);
            if let Some(entry) = self.pgm.positions.as_mut().and_then(|c| c.geometry.get_mut(n as usize)) {
                entry.position = Position::Copy { slot_0, slot_1 };
            }
            return true;
        }
        let value = match entry.position {
            Position::Spline(k) => {
                let points = control_point_positions(&self.spline(g).curve);
                if let Some(caches) = self.pgm.positions.as_mut() {
                    caches.splines[k].current = points;
                }
                None
            }
            Position::Set(_) => None,
            _ => Some(self.stored_value(g)),
        };
        let mut slot_1 = Transform2d::IDENTITY;
        slot_1.copy_from(&slots[1]);
        let mut kept = Transform2d::IDENTITY;
        kept.copy_from(&slots[current_slot(state, set)]);
        let current = StoredCurrent {
            value,
            slot_1,
            state: kept,
            inverted: matches!(entry.position, Position::Circle(..)) && self.geometry(g).inverted(),
        };
        if set {
            let geometry = self.geometry_mut(g);
            geometry.slots.rigid = None;
            geometry.slots.rigid_copy = None;
        }
        if let Some(entry) = self.pgm.positions.as_mut().and_then(|c| c.geometry.get_mut(n as usize)) {
            entry.current = Some(current);
        }
        true
    }

    /// Slot 25 (`delete_rigid`, 0x5b0ae0) and slot 24 (`initialise_for_resolve`, 0x5b1bb0) of the geometry of `g`:
    /// the rigid transforms go, and each of the five transform slots gets `set_identity`, which keeps the kind of its
    /// scale. The port takes the manager globals byte +23 as 0, thus slot 4 does not keep its value. O(1).
    ///
    /// # Panics
    ///
    /// For a uni- or a bi-scalable set (the types 8 and 9), whose slots get `set_directed_identity`.
    fn clear_geometry_for_resolve(&mut self, g: Id<GNode>) {
        let geometry = self.geometry_mut(g);
        if matches!(geometry.kind.0, 8 | 9) {
            not_ported(
                "initialise_for_resolve of a uni- or a bi-scalable set (set_directed_identity) in the positions caches",
                0x5b_1bb0,
            );
        }
        geometry.slots.rigid = None;
        geometry.slots.rigid_copy = None;
        for t in &mut geometry.slots.slots {
            t.set_identity();
        }
    }

    /// `DCM2_geometry::set_current_inverted(inverted)` (0x663880): for a circle (the type bits 0x404), bit 2 of
    /// [`crate::model::geometry::Geometry::inversion_376`] (the mask 4) gets `inverted`. O(1).
    fn set_current_inverted(&mut self, g: Id<GNode>, inverted: bool) {
        let geometry = self.geometry_mut(g);
        if geometry.type_bit & 0x404 != 0 {
            geometry.inversion_376 = (geometry.inversion_376 & !4) | if inverted { 4 } else { 0 };
        }
    }

    /// `place_geometry_in_current_position(g2)` (slot 8) of the entry `n` of the geometry of `g`: the geometry gets
    /// the current position of [`Self::store_current_entry`]. The result is `true`. O(1), and O(n) in the control
    /// points of a spline.
    ///
    /// - A point (0x5765e0), a line (0x576ab0), a circle (0x577920), or an ellipse (0x577480) entry: a circle first
    ///   gets the kept inversion ([`Self::set_current_inverted`]). Then slot 25 and slot 24 of the geometry
    ///   ([`Self::clear_geometry_for_resolve`]), the kept value (`initialise_*`), the transform slot 1, and the slot of
    ///   the present state ([`current_slot`]).
    /// - A spline entry (0x574900): the two transforms, then the kept control points
    ///   (`DCM2_spline::set_current_control_point_positions`, 0x8266a0).
    /// - A set entry (0x570be0): the slot 1 and the slot of the present state for a set, then slot 25 (`delete_rigid`).
    /// - The entry of a copy geometry (0x570ba0): its two transforms go into the slots 0 and 1 of the geometry.
    ///
    /// A point entry with no store reads the values of its constructor (0x583b20): (0, 0) and two identities.
    ///
    /// # Panics
    ///
    /// With no entry `n`, and for an entry of the other classes with no store (the values of the constructors have no
    /// port).
    pub(crate) fn place_current_entry(&mut self, g: Id<GNode>, n: u32) -> bool {
        let Some(entry) = self
            .pgm
            .positions
            .as_ref()
            .and_then(|c| c.geometry.get(n as usize))
            .copied()
        else {
            not_ported("place_geometry_in_current_position with no entry", 0x57_65e0);
        };
        if let Position::Copy { slot_0, slot_1 } = entry.position {
            let slots = &mut self.geometry_mut(g).slots.slots;
            slots[0].copy_from(&slot_0);
            slots[1].copy_from(&slot_1);
            return true;
        }
        let current = match (entry.current, entry.position) {
            (Some(current), _) => current,
            (None, Position::Point(_)) => StoredCurrent {
                value: Some(Position::Point(Vec2::ZERO)),
                slot_1: Transform2d::IDENTITY,
                state: Transform2d::IDENTITY,
                inverted: false,
            },
            (None, _) => not_ported(
                "place_geometry_in_current_position of an entry with no store of the current position (the values \
                 of the constructor)",
                0x57_65e0,
            ),
        };
        let state = self.globals.apply_state;
        match entry.position {
            Position::Set(_) => {
                let geometry = self.geometry_mut(g);
                geometry.slots.slots[1].copy_from(&current.slot_1);
                geometry.slots.slots[current_slot(state, true)].copy_from(&current.state);
                geometry.slots.rigid = None;
                geometry.slots.rigid_copy = None;
            }
            Position::Spline(k) => {
                let geometry = self.geometry_mut(g);
                geometry.slots.slots[1].copy_from(&current.slot_1);
                geometry.slots.slots[current_slot(state, false)].copy_from(&current.state);
                let points = self
                    .pgm
                    .positions
                    .as_ref()
                    .map(|c| c.splines[k].current.clone())
                    .unwrap_or_default();
                self.set_current_control_point_positions(g, &points);
            }
            _ => {
                if matches!(entry.position, Position::Circle(..)) {
                    self.set_current_inverted(g, current.inverted);
                }
                self.clear_geometry_for_resolve(g);
                if let Some(value) = current.value {
                    self.initialise_geometry(g, value);
                }
                let geometry = self.geometry_mut(g);
                geometry.slots.slots[1].copy_from(&current.slot_1);
                geometry.slots.slots[current_slot(state, false)].copy_from(&current.state);
            }
        }
        true
    }

    /// `place_geometry_in_initial_position(null, false)` (slot 6) of the entry `n` of the geometry of `g`. The
    /// result is `true`. O(1), and O(n) in the control points of a spline.
    ///
    /// - A point (0x570680) or a line (0x570520) entry: slot 25 and slot 24 of the geometry
    ///   ([`Self::clear_geometry_for_resolve`]), then the initial position (point +184, line +200 and +216) goes into
    ///   the original of the geometry (slot 177, the geometry itself for an entry that is not a copy entry).
    /// - The entry of a copy geometry (0x57bc70): slot 0 of the copy gets the inverse of the transform from the initial
    ///   position of the entry of the original to the copy in the state of its id ([`Self::entry_transform_in_state`]).
    /// - A circle (0x573ee0) or an ellipse (0x573ce0) entry: with the argument `false` the entry reads its position
    ///   (circle +168 and +184, ellipse +168 thru +215), not the initial position. A circle first gets bit 1 of its
    ///   word +264 as its inversion, which `store_from_fvalue` always clears.
    /// - A spline entry (0x573580): only with as many control points as the entry and no start shape (+512, which the
    ///   port does not make), the initial control points (+344).
    /// - A set entry (0x574770): slot 1 gets the identity, the slot of the state for a set gets the position (+1224),
    ///   then slot 25 (`delete_rigid`).
    ///
    /// # Panics
    ///
    /// With no entry `n`, and for a scale in the transform of the entry of the original of a copy (`then_offset`).
    pub(crate) fn place_initial_entry(&mut self, g: Id<GNode>, n: u32) -> bool {
        let Some(entry) = self
            .pgm
            .positions
            .as_ref()
            .and_then(|c| c.geometry.get(n as usize))
            .copied()
        else {
            not_ported("place_geometry_in_initial_position with no entry", 0x57_0680);
        };
        match entry.position {
            Position::Copy { .. } => {
                // 0x57bc70: T is slot 72 of the entry of the original (slot 1416 of the copy geometry) with the id of
                // the state of the copy, the copy geometry, and `false` (the initial position). An original with no
                // entry leaves the identity. Slot 0 of the copy gets `T.pow(-1)` (0xb1ac90: `set_inverse` with ε).
                let state = self.globals.apply_state;
                let t = self.original_entry(g).map_or(Transform2d::IDENTITY, |original| {
                    self.entry_transform_in_state(g, original.initial_position, transform_id_state(state))
                });
                let mut inverse = Transform2d::IDENTITY;
                inverse.set_identity();
                let _ = inverse.set_inverse(&t, self.globals.resolutions.relative);
                self.geometry_mut(g).slots.slots[0].copy_from(&inverse);
            }
            Position::Set(k) => {
                let position = self.pgm.positions.as_ref().map(|c| c.sets[k].position);
                let state = self.globals.apply_state;
                let mut identity = Transform2d::IDENTITY;
                identity.set_identity();
                let geometry = self.geometry_mut(g);
                geometry.slots.slots[1].copy_from(&identity);
                if let Some(position) = position {
                    geometry.slots.slots[current_slot(state, true)].copy_from(&position);
                }
                geometry.slots.rigid = None;
                geometry.slots.rigid_copy = None;
            }
            Position::Spline(k) => {
                let Some(s) = self.pgm.positions.as_ref().map(|c| c.splines[k].clone()) else {
                    return true;
                };
                if self.spline(g).curve.points.len() == s.value.len() {
                    self.set_current_control_point_positions(g, &s.initial);
                }
            }
            Position::Circle(..) | Position::Ellipse(..) => {
                if matches!(entry.position, Position::Circle(..)) {
                    self.set_current_inverted(g, false);
                }
                self.clear_geometry_for_resolve(g);
                self.initialise_geometry(g, entry.position);
            }
            Position::Point(_) | Position::Line(..) => {
                self.clear_geometry_for_resolve(g);
                self.initialise_geometry(g, entry.initial_position);
            }
        }
        true
    }

    /// `place_geometry_in_previous_position()` (slot 7) of the entry `n` of the geometry of `g`: the geometry gets
    /// the value of the store (`store_from_fvalue`). The result is `true`. O(1), and O(n) in the control points of a
    /// spline.
    ///
    /// - A point (0x570730), a line (0x570610), a circle (0x573ff0), or an ellipse (0x573e30) entry: a circle first
    ///   gets the inversion of the store (bit 2 of +264). Then slot 25 and slot 24 of the geometry
    ///   ([`Self::clear_geometry_for_resolve`]) and the value (point +200, line +232, circle +216, ellipse +264).
    /// - A spline entry (0x573560): the value of the entry (+520) goes into the control points, with no test of the
    ///   count.
    /// - A set entry (0x574600): slot 1 and the slot of the state for a set get the identity, then slot 25
    ///   (`delete_rigid`).
    ///
    /// # Panics
    ///
    /// With no entry `n`, and for the entry of a copy geometry (0x57f060: the transforms of the entry of the
    /// original, slot 72, and `DCM2_transform_2d::pow`).
    pub(crate) fn place_previous_entry(&mut self, g: Id<GNode>, n: u32) -> bool {
        let Some(entry) = self
            .pgm
            .positions
            .as_ref()
            .and_then(|c| c.geometry.get(n as usize))
            .copied()
        else {
            not_ported("place_geometry_in_previous_position with no entry", 0x57_0730);
        };
        match entry.position {
            Position::Copy { .. } => not_ported(
                "place_geometry_in_previous_position of the entry of a copy geometry (the transforms of the entry of \
                 the original and DCM2_transform_2d::pow)",
                0x57_f060,
            ),
            Position::Set(_) => {
                let state = self.globals.apply_state;
                let mut identity = Transform2d::IDENTITY;
                identity.set_identity();
                let geometry = self.geometry_mut(g);
                geometry.slots.slots[1].copy_from(&identity);
                geometry.slots.slots[current_slot(state, true)].copy_from(&identity);
                geometry.slots.rigid = None;
                geometry.slots.rigid_copy = None;
            }
            Position::Spline(k) => {
                let points = self
                    .pgm
                    .positions
                    .as_ref()
                    .map(|c| c.splines[k].value.clone())
                    .unwrap_or_default();
                self.set_current_control_point_positions(g, &points);
            }
            _ => {
                if matches!(entry.position, Position::Circle(..)) {
                    self.set_current_inverted(g, entry.inverted);
                }
                self.clear_geometry_for_resolve(g);
                self.initialise_geometry(g, entry.value);
            }
        }
        true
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
            (Position::Set(_) | Position::Copy { .. }, _) => {
                unreachable!("a set or a copy entry writes only the transforms of its geometry")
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
                current: Vec2::ZERO,
                normal: Vec2::ZERO,
            }
        } else {
            return;
        };
        caches.help.push(HelpEntry {
            d,
            end,
            solved: true,
            position,
        });
    }

    /// `DCM2_idim_sys_manager::set_not_solved_cache_flags()` (0x8212e0) of slot 75 (0x8109a0). O(n) in the nodes.
    ///
    /// With no geometry positions cache or no help point positions cache, the result is the manager globals byte
    /// +24. Else `mark_all_as_solved` (0x5828c0, 0x6194d0) writes 1 into the flag of each entry of the two caches,
    /// and each partition of the list, from the head, gets `mark_unsolved_cached_geometries` (0x821260,
    /// [`Self::mark_unsolved_cached_geometries`]) and `mark_unsolved_cached_help_points` (0x81f0d0,
    /// [`Self::mark_unsolved_cached_help_points`]). The result is then `true`.
    pub(crate) fn set_not_solved_cache_flags(&mut self) -> bool {
        let Some(mut caches) = self.pgm.positions.take() else {
            return self.pgm.internal_evaluate;
        };
        for entry in &mut caches.geometry {
            entry.solved = true;
        }
        for entry in &mut caches.help {
            entry.solved = true;
        }
        for p in self.partition_list.clone() {
            let q = &self.partitions[p];
            let lists = [
                Some(q.resolved),
                Some(q.unknown),
                Some(q.unresolved),
                q.plan.level_1_list,
            ];
            for list in lists.into_iter().flatten() {
                self.mark_unsolved_cached_geometries(list, &mut caches);
            }
            self.mark_unsolved_cached_help_points(p, &mut caches);
        }
        self.pgm.positions = Some(caches);
        true
    }

    /// `DCM2_g_node_list::mark_unsolved_cached_geometries(gpc)` (0x821160) of the list `list`, from the head. O(n) in
    /// the nodes, the members of the sets, and the copies of the dependee solvers.
    ///
    /// For each node g: first the member list of a set (slot 26), then the list of the dependee solver of g (+368,
    /// its list +16). Then a node whose internal status is 11 thru 13 (`good_solved_internal_status`, 0x60b0c0) or
    /// that is fixed (+140 is 0) is passed. A geometry (no type bit of 0xA703800) writes 0 into the flag of its entry
    /// (+384), if it has one.
    ///
    /// # Panics
    ///
    /// For a variable g node that is not solved: slot 310 and slot 309 give the entry of its variable.
    fn mark_unsolved_cached_geometries(&self, list: Id<crate::model::list::NodeList<GNode>>, caches: &mut Caches) {
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(data) = &self.g_nodes[g].app_set {
                self.mark_unsolved_cached_geometries(data.members, caches);
            }
            if let Some(id) = self.g_nodes[g].dependee_solver {
                self.mark_unsolved_cached_geometries(self.dependee_solvers[id].nodes, caches);
            }
            let node = &self.g_nodes[g];
            if matches!(self.s_status(g), 11..=13) || node.fixed == crate::system::nodes::FixedState::FIXED {
                continue;
            }
            let geometry = self.geometry(g);
            if geometry.type_bit & NOT_GEOMETRY == 0 {
                if let Some(i) = geometry.position_cache {
                    caches.geometry[i as usize].solved = false;
                }
            } else if self.is_variable_g(g) {
                not_ported(
                    "the entry of a variable g node in DCM2_g_node_list::mark_unsolved_cached_geometries",
                    0x82_1160,
                );
            }
        }
    }

    /// `DCM2_idimension_system::mark_unsolved_cached_help_points()` (0x81f0d0) of the partition `p`:
    /// `DCM2_d_node_list::mark_unsolved_cached_help_points` (0x81f040) on the dimension list (+104) and the system
    /// dimension list (+144). The list +136 has no node in the port. O(n) in the d nodes.
    ///
    /// Each d node whose internal status is not 11 thru 13 (`DCM2_v_node::good_solved_internal_status`) gives
    /// `mark_cached_help_points_as_unsolved` (0x80d480) to each end of its main dimension data: the help object of
    /// the end writes 0 into the flag of its entry (+40 of the help object, +32 of the entry). The flagged stack of the
    /// help objects of the original only keeps each help object one time.
    fn mark_unsolved_cached_help_points(&self, p: Id<Partition>, caches: &mut Caches) {
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        let lists = [self.partitions[p].dimensions, self.partitions[p].system_dimensions];
        for list in lists {
            for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list) {
                let node = &self.d_nodes[d];
                if matches!(node.s_status[k], 11..=13) {
                    continue;
                }
                for end in 0..2 {
                    let index = match (&node.data.parameters[end], &node.data.vectors[end]) {
                        (Some(e), _) => e.help.cache,
                        (None, Some(e)) => e.cache,
                        (None, None) => None,
                    };
                    if let Some(i) = index {
                        caches.help[i as usize].solved = false;
                    }
                }
            }
        }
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
            match entry.position {
                Position::Spline(k) => {
                    caches.geometry[i].initial =
                        self.set_spline_starting_position(g, &caches.splines[k], mode, entry.initial);
                }
                Position::Set(k) => {
                    caches.geometry[i].initial = self.set_set_starting_position(g, &caches.sets[k], mode);
                }
                Position::Copy { .. } => {}
                _ => self.set_starting_position(g, &mut caches.geometry[i], mode),
            }
        }
        true
    }

    /// `DCM2_spline_g_node_data::update_spline_internal_geometries_from_spline(true)` (0x8241d0) of the spline `g`.
    /// O(1) for a spline with no control g nodes and no interpolation conditions.
    ///
    /// Only the original of a split (slot 62) acts. The function reads three lists of control points: P, those of the
    /// "inter" copy (`get_previous_control_point_positions`, the list +2488), I, those of the "previous" copy
    /// (`get_initial_control_point_positions`, the list +3200), and C, the current ones in the present apply state
    /// (slot 142, `spline_control_point(i, false, true)`). Each control g node i for which slot 55 gives 1 (a node of
    /// the system) acts on the geometry of its original (slot 177):
    ///
    /// 1. `initialise_point(P[i])` (slot 205): the cached value becomes P\[i\].
    /// 2. `transform_initial_point_to(I[i], false)` (slot 218, 0x825ad0): slot 1 becomes the translation from the
    ///    value with no transform to I\[i\].
    /// 3. `transform_current_point_to(C[i], false)` (slot 219, 0x825c10): the slot of the present state gets the
    ///    translation from the value in the present state to C\[i\] (`then_translate`).
    ///
    /// Then each interpolation condition writes its measured vector into its dependent g node and its variables.
    /// With no control g node of the system and no condition, nothing changes. O(n) in the control points.
    ///
    /// # Panics
    ///
    /// For a spline with an interpolation condition (the walk of the conditions has no port), and for an internal
    /// control g node that is not a point or whose geometry is a copy.
    pub(crate) fn update_spline_internal_geometries_from_spline(&mut self, g: Id<GNode>) {
        if self.split_original(g) != g {
            return;
        }
        let spline = self.spline(g);
        let internal: Vec<(usize, Id<GNode>)> = spline
            .control_nodes
            .iter()
            .enumerate()
            .filter_map(|(i, cp)| cp.filter(|&cp| self.system_node(cp)).map(|cp| (i, cp)))
            .collect();
        let has_conditions = !spline.conditions.is_empty();
        if !internal.is_empty() {
            let inter = control_point_positions(&spline.inter);
            let initial = control_point_positions(&spline.previous);
            let view = self.bond_globals().view;
            let current: Vec<Vec2> = {
                let geometry = self.bond_geometry(g);
                (0..self.spline(g).curve.points.len())
                    .map(|i| crate::construct::identical::spline_control_point(&geometry, i, &view))
                    .collect()
            };
            for (i, cp) in internal {
                let geometry = self.geometry(cp);
                if geometry.original.is_some() || geometry.kind != crate::model::kinds::GeometryKind::POINT {
                    not_ported(
                        "update_spline_internal_geometries_from_spline of an internal control g node that is not a \
                         point or whose geometry is a copy",
                        0x82_41d0,
                    );
                }
                self.initialise_geometry(cp, Position::Point(inter[i]));
                let mut t = Transform2d::IDENTITY;
                t.set_translation(initial[i] - inter[i]);
                self.geometry_mut(cp).slots.slots[1].copy_from(&t);
                let v = self.bond_geometry(cp).value(&view);
                self.geometry_mut(cp).slots.slots[view.state.slot()].then_translate(current[i] - v);
            }
        }
        if has_conditions {
            not_ported(
                "update_spline_internal_geometries_from_spline of a spline with interpolation conditions",
                0x82_41d0,
            );
        }
    }

    /// The two walks of `set_starting_positions` (slot 61) and of `update_geom_transforms_from_internal_cache` (slot
    /// 78) on the partitions `partitions`: `DCM2_g_node_list::update_spline_internal_geometries_from_splines`
    /// (0x824720) and `update_copy_geometry_transforms_from_originals(false)` (0x8209f0) on the resolved, the unknown,
    /// and the unresolved list. O(n) in the nodes, the members of the sets, and the copies of the dependee solvers.
    ///
    /// The first walk gives the member list of a set (slot 26) to the same walk. Each other node first gives the list
    /// of its dependee solver (+368, its list +16) to the walk, then a spline geometry (no type bit of 0xA703800)
    /// gets [`Self::update_spline_internal_geometries_from_spline`]. The second walk goes into the member list of a set
    /// and the list of the dependee solver of each node. Then each geometry gets `update_type_class_data_after_pgm`
    /// (0xb39810, an empty function), and a geometry that is not its own original (slot 177) gets slot 45 of the copy
    /// ([`Self::update_copies_of_list`]).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::update_spline_internal_geometries_from_spline`].
    pub(crate) fn update_internals_and_copies(&mut self, partitions: &[Id<Partition>]) {
        for &p in partitions {
            let q = &self.partitions[p];
            for list in [q.resolved, q.unknown, q.unresolved] {
                self.update_spline_internals_of_list(list);
            }
        }
        for &p in partitions {
            let q = &self.partitions[p];
            let lists = [q.resolved, q.unknown, q.unresolved];
            for list in lists {
                self.update_copies_of_list(list);
            }
        }
    }

    /// `DCM2_g_node_list::update_spline_internal_geometries_from_splines` (0x824720) of the list `list`. O(n).
    fn update_spline_internals_of_list(&mut self, list: Id<crate::model::list::NodeList<GNode>>) {
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.update_spline_internals_of_list(members);
                continue;
            }
            if let Some(id) = self.g_nodes[g].dependee_solver {
                self.update_spline_internals_of_list(self.dependee_solvers[id].nodes);
            }
            let geometry = self.geometry(g);
            if geometry.type_bit & NOT_GEOMETRY == 0 && geometry.kind == crate::model::kinds::GeometryKind::SPLINE {
                self.update_spline_internal_geometries_from_spline(g);
            }
        }
    }

    /// `DCM2_g_node_list::update_copy_geometry_transforms_from_originals(false)` (0x8209f0) of the list `list`. O(n).
    ///
    /// Slot 45 of a copy geometry (`DCM2_copy_geometry::update_copy_geometry_transforms_from_original`, slot 360 of
    /// the node) copies the transform slots 0, 1, and 2 of its original (slot 177, +392) into its own slots.
    fn update_copies_of_list(&mut self, list: Id<crate::model::list::NodeList<GNode>>) {
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(members) = self.g_nodes[g].app_set.as_ref().map(|data| data.members) {
                self.update_copies_of_list(members);
            }
            if let Some(id) = self.g_nodes[g].dependee_solver {
                self.update_copies_of_list(self.dependee_solvers[id].nodes);
            }
            let geometry = self.geometry(g);
            if geometry.type_bit & NOT_GEOMETRY != 0 {
                continue;
            }
            if let Some(original) = geometry.original {
                let slots: [Transform2d; 3] = std::array::from_fn(|k| self.geometries[original].slots.slots[k]);
                let geometry = self.geometry_mut(g);
                for (k, t) in slots.iter().enumerate() {
                    geometry.slots.slots[k].copy_from(t);
                }
            }
        }
    }

    /// `DCM2_spline_position_cache::set_starting_position(mode)` (0x581a30) of the entry `s` of the spline `g`. The
    /// result is the new byte +49 of the entry (`initial` before the call). O(n) in the control points.
    ///
    /// The entry acts only if the spline has as many control points as the value of the entry, and no start shape
    /// (+512, which the port does not make). With `DCM_UNDO_TO_INITIAL` (0), a rigid entry writes the value into the
    /// control points, slot 1 gets the transform of the entry ([`spline_entry_transform`], case 1), and slot 0 the
    /// identity. An entry with no flag writes the position into the control points. The byte +49 becomes 1. With an
    /// other mode, the value goes into the control points, a rigid entry writes the same slot 1 and the inverse of it
    /// into slot 0 (`DCM2_transform_2d::pow(-1, L, A, E, Lg)`, 0xb1ac90, is `set_inverse(T, E)`), and the byte +49
    /// becomes 0.
    fn set_spline_starting_position(&mut self, g: Id<GNode>, s: &SplineEntry, mode: i32, initial: bool) -> bool {
        if self.spline(g).curve.points.len() != s.value.len() {
            return initial;
        }
        if mode != 0 {
            self.set_current_control_point_positions(g, &s.value);
            if s.rigid {
                let t = spline_entry_transform(s);
                let relative = self.globals.resolutions.relative;
                let mut inverse = Transform2d::IDENTITY;
                let _ = inverse.set_inverse(&t, relative);
                let geometry = self.geometry_mut(g);
                geometry.slots.slots[1].copy_from(&t);
                geometry.slots.slots[0].copy_from(&inverse);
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
    /// Each other mode (`DCM_UNDO_TO_PREVIOUS`) writes the same value and slot 1, then slot 0 gets
    /// `DCM2_transform_2d::pow(-1, L, A, E, Lg)` (0xb1ac90) of the transform of slot 1, which for the power −1 is
    /// `set_inverse(T, E)`, the byte +49 becomes 0, and a circle gets bit 2 of +376 from the bit 2 of its word +264
    /// (`set_current_inverted`, the inversion of the store).
    fn set_starting_position(&mut self, g: Id<GNode>, entry: &mut GeometryEntry, mode: i32) {
        self.initialise_geometry(g, entry.value);
        let t = self.entry_value_to_position(entry);
        let relative = self.globals.resolutions.relative;
        let geometry = self.geometry_mut(g);
        geometry.slots.slots[1].copy_from(&t);
        let mut slot_0 = Transform2d::IDENTITY;
        if mode == 0 {
            slot_0.set_identity();
        } else {
            let _ = slot_0.set_inverse(&t, relative);
        }
        geometry.slots.slots[0].copy_from(&slot_0);
        entry.initial = mode == 0;
        if matches!(entry.position, Position::Circle(..)) && geometry.type_bit & 0x404 != 0 {
            let inverted = mode != 0 && entry.inverted;
            geometry.inversion_376 = (geometry.inversion_376 & !4) | if inverted { 4 } else { 0 };
        }
    }

    /// Slot 72 of the entry `n` of the geometry of `g` (`transform(T, id, null, position)`: point 0x5720e0, line
    /// 0x571a30, circle 0x5715e0, ellipse 0x570c70). The base of the transform is the position of the entry (+168)
    /// with `position`, else its initial position (point +184, line +200, circle +192, ellipse +216). The id 1 gives
    /// the transform from the value of the entry to the base ([`Self::entry_value_to_position`]), and the ids 0, 2, 3,
    /// and 4 the transform from the base to the geometry in the apply states 4, 5, 7, and 11
    /// ([`Self::entry_transform_in_state`]). O(1).
    ///
    /// # Panics
    ///
    /// With no entry `n`, for an id other than 0 thru 4, and for the entries of a spline, a set, or a copy geometry.
    pub(crate) fn entry_transform(&self, g: Id<GNode>, n: u32, id: i32, position: bool) -> Transform2d {
        let Some(mut entry) = self
            .pgm
            .positions
            .as_ref()
            .and_then(|c| c.geometry.get(n as usize))
            .copied()
        else {
            not_ported(
                "the transform of a geometry with no entry of the positions caches",
                0x57_20e0,
            );
        };
        if !matches!(
            entry.position,
            Position::Point(_) | Position::Line(..) | Position::Circle(..) | Position::Ellipse(..)
        ) {
            not_ported(
                "the transform (slot 72) of the entry of a spline, a set, or a copy geometry",
                0x57_20e0,
            );
        }
        if !position {
            entry.position = entry.initial_position;
        }
        match id {
            1 => self.entry_value_to_position(&entry),
            0 => self.entry_position_to_state_4(g, &entry),
            2 => self.entry_transform_in_state(g, entry.position, ApplyState(5)),
            3 => self.entry_transform_in_state(g, entry.position, ApplyState(7)),
            4 => self.entry_transform_in_state(g, entry.position, ApplyState(11)),
            _ => not_ported(
                &format!("the transform (slot 72) of an entry with the id {id}"),
                0x57_20e0,
            ),
        }
    }

    /// Slot 72 of the entry `entry` with the id 1 and its position (`transform(T, 1, null, true)`: point 0x5720e0,
    /// line 0x571a30, circle 0x5715e0, ellipse 0x570c70): the transform from the value of the entry to its position.
    /// O(1).
    ///
    /// The translation from the value to the position, then for a line and an ellipse `then_rotate(position, cross,
    /// dot, linear, angular, relative)` with the cross and the dot product of the two directions, then for a circle
    /// and an ellipse the change of the radii (`then_offset_1`, `then_offset_2`).
    fn entry_value_to_position(&self, entry: &GeometryEntry) -> Transform2d {
        let r = self.globals.resolutions;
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
        t
    }

    /// Slot 72 of the entry `entry` of `g` with the id 0 and its position (`transform(T, 0, null, true)`): the
    /// transform from the position of the entry to the geometry in the apply state 4 (`DCM2_apply_transforms(4)`),
    /// with the readers of the transformed geometry. O(1).
    ///
    /// - A point: the translation from the position to the point (slot 50).
    /// - A line: the translation from the position to the base point q (slot 51), then `then_rotate(q, cross, dot)`
    ///   with the products of the direction (slot 52, `D3U_dir2` with the normalisation) and the direction of the
    ///   position.
    /// - A circle: the translation to the centre (slot 53), then `then_offset_1` of the radius (slot 54) minus the
    ///   radius of the position.
    /// - An ellipse: the translation to the centre c (slot 55), `then_rotate(c, cross, dot)` with the direction (slot
    ///   56), then `then_offset_1` and `then_offset_2` of the major (slot 57) and the minor radius (slot 58) minus those
    ///   of the position.
    fn entry_position_to_state_4(&self, g: Id<GNode>, entry: &GeometryEntry) -> Transform2d {
        self.entry_transform_in_state(g, entry.position, ApplyState(4))
    }

    /// Slot 72 of an entry (`transform(T, id, geometry, from_position)`: point 0x5720e0, line 0x571a30, circle
    /// 0x5715e0, ellipse 0x570c70) with the stored position `from` (the position for `true`, the initial position
    /// for `false`) and the readers of the geometry of `g` in the apply state `state`: the id 0 gives the state 4, 2
    /// the state 5, 3 the state 7, and 4 the state 11. Refer to [`Self::entry_position_to_state_4`] for the steps. A
    /// geometry of a type other than that of the entry gives the identity (the slot gives 0 and writes nothing; a
    /// circle and a fixed-radius circle match). O(1).
    fn entry_transform_in_state(&self, g: Id<GNode>, from: Position, state: ApplyState) -> Transform2d {
        let r = self.globals.resolutions;
        let mut view = self.bond_globals().view;
        view.state = state;
        let geometry = self.bond_geometry(g);
        let mut t = Transform2d::IDENTITY;
        let kind = self.geometry(g).kind.0;
        let same_type = match from {
            Position::Point(_) => kind == 0,
            Position::Line(..) => kind == 1,
            Position::Circle(..) => matches!(kind, 2 | 12),
            Position::Ellipse(..) => kind == 3,
            _ => true,
        };
        if !same_type {
            return t;
        }
        match from {
            Position::Point(p) => t.set_translation(geometry.value(&view) - p),
            Position::Line(p, e) => {
                let q = geometry.line_base_point(&view);
                let d = geometry.line_direction(&view, true, true).normalised();
                t.set_translation(q - p);
                t.then_rotate_composed(q, cross(d, e), dot(d, e), r.linear, r.angular, r.relative);
            }
            Position::Circle(p, a) => {
                t.set_translation(geometry.value(&view) - p);
                then_offset(&mut t, false, geometry.radius(&view) - a);
            }
            Position::Ellipse(p, e, a1, a2) => {
                let c = geometry.ellipse_centre(&view, true);
                let (major, minor) = (
                    geometry.ellipse_major_radius(&view, true),
                    geometry.ellipse_minor_radius(&view, true),
                );
                let d = geometry.ellipse_direction(&view, true, true).normalised();
                t.set_translation(c - p);
                t.then_rotate_composed(c, cross(d, e), dot(d, e), r.linear, r.angular, r.relative);
                then_offset(&mut t, false, major - a1);
                then_offset(&mut t, true, minor - a2);
            }
            Position::Spline(_) | Position::Set(_) | Position::Copy { .. } => {
                unreachable!("a spline, a set, or a copy entry has its own update")
            }
        }
        t
    }

    /// `DCM2_idim_sys_manager::update_geom_transforms_from_internal_cache(a1, a2)` (0x824900) of slot 78 (0x810a90).
    /// O(n) in the entries and the nodes.
    ///
    /// With no geometry positions cache, the result is the manager globals byte +24. Else:
    ///
    /// 1. `restore_computed_cp_on_splines` (0x819440): each spline of the resolved list of each partition of the stack,
    ///    from the head, for which slot 55 (`system(false)`) is false gets `DCM2_spline::set_from_computed`
    ///    (0x5dd3b0): the current curve becomes the "computed" copy of the apply state.
    /// 2. `DCM2_geometry_positions_cache::update_geometry_transforms_from_cache(a1, a2)` (0x582610): three walks of
    ///    the entries with a geometry, by the type of the geometry (slot 13 of the entry): first the types other than 4
    ///    thru 8 and 10, then the types 4 thru 6, then 7, 8, and 10. Refer to [`Self::update_entry_transforms`] and
    ///    [`Self::update_spline_entry`].
    /// 3. On each partition of the list: `update_spline_internal_geometries_from_splines(false)` (0x824720) on the
    ///    resolved, the unknown, and the unresolved list, then `update_copy_geometry_transforms_from_originals(false)`
    ///    (0x8209f0) on the same lists (refer to [`Self::update_internals_and_copies`]).
    ///
    /// The result is the logical and of the steps, which give `true` in the port.
    ///
    /// # Panics
    ///
    /// For `a1` false or `a2` true: the mock calls the slot with (1, 0) only. For a rigid spline entry and for the stops
    /// of step 3.
    pub(crate) fn update_geom_transforms_from_internal_cache(&mut self, a1: bool, a2: bool) -> bool {
        let Some(caches) = self.pgm.positions.take() else {
            return self.pgm.internal_evaluate;
        };
        if !a1 || a2 {
            not_ported(
                "update_geometry_transforms_from_cache other than (true, false) (the transform of slot 0 from the \
                 inverse of slot 1, and slot 2)",
                0x58_2610,
            );
        }
        for p in self.stack_partitions() {
            for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
                if !self.system_node(g) && self.geometry(g).kind == crate::model::kinds::GeometryKind::SPLINE {
                    let i = crate::system::spline_regenerate::computed_index(self.globals.apply_state);
                    let spline = self.spline_mut(g);
                    spline.curve = spline.computed[i].clone();
                    spline.update_limits();
                }
            }
        }
        let kind_of = |s: &Self, i: usize, entry: &GeometryEntry| {
            s.geometry_of_entry(entry, i).map(|g| (g, s.geometry(g).kind.0))
        };
        let passes: [fn(i32) -> bool; 3] = [
            |k| !(4..=8).contains(&k) && k != 10,
            |k| (4..=6).contains(&k),
            |k| matches!(k, 7 | 8 | 10),
        ];
        let mut ok = true;
        for pass in passes {
            for i in 0..caches.geometry.len() {
                let entry = caches.geometry[i];
                let Some((g, kind)) = kind_of(self, i, &entry) else {
                    continue;
                };
                if !pass(kind) {
                    continue;
                }
                match entry.position {
                    Position::Spline(k) => self.update_spline_entry(g, &caches.splines[k]),
                    Position::Set(k) => ok &= self.update_set_entry(g, &caches.sets[k]),
                    Position::Copy { .. } => {}
                    _ => self.update_entry_transforms(g, &entry),
                }
            }
        }
        self.pgm.positions = Some(caches);
        let partitions = self.partition_list.clone();
        self.update_internals_and_copies(&partitions);
        ok
    }

    /// `update_geometry_transforms_from_cache(true, false)` of the entry `entry` of `g`: point 0x57df50, line 0x57c430,
    /// circle 0x5788c0, ellipse 0x57c8a0. O(1).
    ///
    /// T1 is the transform from the value to the position ([`Self::entry_value_to_position`]), and T0 the transform
    /// from the position to the geometry in the apply state 4 ([`Self::entry_position_to_state_4`]): the argument
    /// `a1` sends each entry to this path, also a solved entry and an entry in a set. Then the geometry gets the value
    /// of the entry (slot 205 thru 209, [`Self::initialise_geometry`]), slot 1 gets T1, and slot 0 gets T0. A circle
    /// then gets `set_inter_inverted` (bit 1 of +376) from bit 2 of the word +264 of the entry, and
    /// `set_previous_inverted` (bit 0) from bit 1 of the word, which only `store_current_geometry_position` writes:
    /// it is 0 in the port.
    fn update_entry_transforms(&mut self, g: Id<GNode>, entry: &GeometryEntry) {
        let t1 = self.entry_value_to_position(entry);
        let t0 = self.entry_position_to_state_4(g, entry);
        self.initialise_geometry(g, entry.value);
        let geometry = self.geometry_mut(g);
        geometry.slots.slots[1].copy_from(&t1);
        geometry.slots.slots[0].copy_from(&t0);
        if matches!(entry.position, Position::Circle(..)) && geometry.type_bit & 0x404 != 0 {
            geometry.inversion_376 = if entry.inverted {
                geometry.inversion_376 | 2
            } else {
                geometry.inversion_376 & !2
            };
            geometry.inversion_376 &= !1;
        }
    }

    /// `DCM2_spline_position_cache::update_geometry_transforms_from_cache(true, false)` (0x586a00) of the entry `s` of
    /// the spline `g`. O(n) in the control points.
    ///
    /// The entry acts only if the spline has as many control points as the entry (+688) and no start shape (+512,
    /// which the port does not make). Then `set_previous_control_point_positions` (0x826550) writes the value of the
    /// entry (+520) into the control points of the curve +2104 ("inter" in the port), and
    /// `set_initial_control_point_positions` (0x8265f0) writes the position (+168) into the curve +2816 ("previous"
    /// in the port): `DCM2_spl_2d::set_cp` with the weights of the curve. An entry with the flag +872 then gets the
    /// rigid transforms ([`Self::update_rigid_spline_entry`]). Each entry then gets `store_computed` (0x5dd350): the
    /// argument `a1` keeps the current control points.
    ///
    /// # Panics
    ///
    /// As [`Self::update_rigid_spline_entry`].
    fn update_spline_entry(&mut self, g: Id<GNode>, s: &SplineEntry) {
        if self.spline(g).curve.points.len() != s.value.len() {
            return;
        }
        let set_cp = |curve: &mut crate::model::spline::BsCurve, points: &[Vec2]| {
            for (cp, p) in curve.points.iter_mut().zip(points) {
                let w = cp[2];
                *cp = [p.x * w, p.y * w, w];
            }
        };
        let spline = self.spline_mut(g);
        set_cp(&mut spline.inter, &s.value);
        set_cp(&mut spline.previous, &s.position);
        if s.rigid {
            self.update_rigid_spline_entry(g, s);
        }
        // `store_computed` (0x5dd350) is `DCM2_spl_2d::reload` of the copy of the apply state: the control points with
        // the transform of the spline in the state (the pgm seeds 1830 and 3162: a rigid spline entry with the solved
        // transforms in the slots 0 and 1 gives the transformed control points to the next debug transmit).
        let i = crate::system::spline_regenerate::computed_index(self.globals.apply_state);
        let copy = self.reload_curve(g);
        self.spline_mut(g).computed[i] = copy;
    }

    /// The path of the flag +872 of `DCM2_spline_position_cache::update_geometry_transforms_from_cache(true, false)`
    /// (0x586a00, the decompiled lines 146 thru 296) for the entry `s` of the spline `g`. O(n) in the control points.
    ///
    /// 1. C0 and C5 are the control points of the spline in the present apply state and in the state 5
    ///    (`get_current_control_point_positions`, 0x826610: `spline_control_point(i, false, true)`).
    /// 2. Each control point i gets a new `DCM2_point` at the value i of the entry (+520). Its slot 1 gets the
    ///    translation from the value to the position i (+168, `transform_initial_point_to`, 0x825ad0). Then
    ///    `transform_current_point_to(C0[i], false)` (0x825c10) in the present state and `transform_current_point_to(
    ///    C5[i], false)` in the state 5 add the translation from the value of the point in that state to the control
    ///    point (`then_translate` of the slot of the state).
    /// 3. A `DCM2_scalably_rigid_geometry_analyser` of the points ([`ScalablyRigidAnalyser`]) gives T1
    ///    (`calculate_scalably_rigid_transform(1)`). The geometry has no PGM frustum pointer (only slot 31 writes it),
    ///    thus T0 is `calculate_scalably_rigid_transform(0)`. The argument `a2` is `false`: no slot 2.
    /// 4. The control points of the spline get the value of the entry (`set_current_control_point_positions`), the
    ///    transform slot 1 gets T1, and the slot 0 gets T0.
    ///
    /// # Panics
    ///
    /// As [`ScalablyRigidAnalyser::calculate`].
    fn update_rigid_spline_entry(&mut self, g: Id<GNode>, s: &SplineEntry) {
        use crate::construct::geometry::{BondGeometry, ViewContext};
        use crate::construct::scalably_rigid::{Resolutions, ScalablyRigidAnalyser};
        let state = self.globals.apply_state;
        let r = self.globals.resolutions;
        let ctx = |state: ApplyState| ViewContext {
            state,
            angular: r.angular,
            epsilon: r.relative,
            renorm: false,
        };
        let (present, state_5) = (ctx(state), ctx(ApplyState(5)));
        let (now, at_5): (Vec<Vec2>, Vec<Vec2>) = {
            let spline = self.bond_geometry(g);
            let n = self.spline(g).curve.points.len();
            let point = |i: usize, c: &ViewContext| crate::construct::identical::spline_control_point(&spline, i, c);
            (
                (0..n).map(|i| point(i, &present)).collect(),
                (0..n).map(|i| point(i, &state_5)).collect(),
            )
        };
        let mut points = Vec::with_capacity(s.value.len());
        for (i, (&value, &position)) in s.value.iter().zip(&s.position).enumerate() {
            let mut p = BondGeometry::new(
                crate::model::kinds::GeometryKind::POINT,
                GeometryValue::Point { position: value },
            );
            let mut t = Transform2d::IDENTITY;
            t.set_translation(position - value);
            p.slots.slots[1] = t;
            for (c, target) in [(&present, now[i]), (&state_5, at_5[i])] {
                let v = p.value(c);
                p.slots.slots[c.state.slot()].then_translate(target - v);
            }
            points.push((p, false));
        }
        let res = Resolutions {
            linear: r.linear,
            angular: r.angular,
            epsilon: r.relative,
            accuracy: self.globals.linear_accuracy,
        };
        let analyser = ScalablyRigidAnalyser::new(points, res, state);
        let (_, t1) = analyser.calculate(1);
        let (_, t0) = analyser.calculate(0);
        self.set_current_control_point_positions(g, &s.value);
        let geometry = self.geometry_mut(g);
        geometry.slots.slots[1].copy_from(&t1);
        geometry.slots.slots[0].copy_from(&t0);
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

    /// `DCM2_idim_sys_manager::update_hp_transforms_from_internal_cache(a1, a2)` (0x818600) of slot 79 (0x810af0).
    /// O(n) in the entries.
    ///
    /// With no help point positions cache, the result is the manager globals byte +24. Else
    /// `update_help_point_transforms_from_cache(a1, a2)` (0x619320) gives slot 3 of each entry with a help object, and
    /// `set_help_points_in_computed_positions(true)` writes the manager globals flag
    /// ([`super::Pgm::help_points_in_computed_positions`]). The result is `true`.
    ///
    /// With `a1`, the flag +32 of the entry has no effect:
    ///
    /// - A help parameter (0x618cd0): with p the parameter (`parameter(true)`) in the present apply state, the base
    ///   parameter gets the previous parameter (+56), slot 1 gets the initial parameter (+48) minus the previous
    ///   parameter, and slot 0 gets p minus the initial parameter.
    /// - A help vector (0x618e30): with v the vector (`vector(true)`) in the present apply state, the base vector gets
    ///   the previous vector (+72), slot 1 gets the initial vector (+56) minus the previous vector, and slot 0 gets v
    ///   minus the initial vector.
    ///
    /// The reads in the apply state 5 go only into slot 2, which `a2` writes.
    ///
    /// # Panics
    ///
    /// For `a1` false or `a2` true: the mock calls the slot with (1, 0) only.
    pub(crate) fn update_hp_transforms_from_internal_cache(&mut self, a1: bool, a2: bool) -> bool {
        let Some(caches) = self.pgm.positions.take() else {
            return self.pgm.internal_evaluate;
        };
        if !a1 || a2 {
            not_ported(
                "update_help_point_transforms_from_cache other than (true, false) (the solved flag of the entries and \
                 slot 2)",
                0x61_9320,
            );
        }
        let state = self.globals.apply_state;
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
                (HelpPosition::Parameter { initial, previous, .. }, Some(e), _) => {
                    let p = e.help.parameter(state, true);
                    e.help.base = previous;
                    e.help.slots[1] = initial - previous;
                    e.help.slots[0] = p - initial;
                }
                (HelpPosition::Vector { initial, previous, .. }, None, Some(e)) => {
                    let v = e.help.vector(state, true);
                    e.help.base = previous;
                    e.help.slots[1] = initial - previous;
                    e.help.slots[0] = v - initial;
                }
                _ => unreachable!("an entry keeps the kind of its help object"),
            }
        }
        self.pgm.positions = Some(caches);
        self.pgm.help_points_in_computed_positions = true;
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
    fn the_current_position_keeps_the_slot_of_the_state_of_the_entry_class() {
        let slot = |state: i32, set: bool| current_slot(ApplyState(state), set);
        // The states of `CSWTCH_368` (0xb96930: 1 0 0 1 1 0 0 0 0 0 1 1 for the states 2 thru 13) use slot 2.
        for state in [2, 5, 6, 12, 13] {
            assert_eq!((slot(state, true), slot(state, false)), (2, 2));
        }
        for state in 7..=9 {
            assert_eq!((slot(state, true), slot(state, false)), (3, 3));
        }
        assert_eq!((slot(10, true), slot(10, false)), (0, 3));
        assert_eq!((slot(11, true), slot(11, false)), (0, 4));
        for state in [0, 1, 3, 4, -1] {
            assert_eq!((slot(state, true), slot(state, false)), (0, 0));
        }
    }

    /// 0x57bc70: the id of the state of the copy (`CSWTCH_368`) selects the state of the readers of slot 72 of a
    /// point entry (0x5720e0: the id 0 reads in the state 4, 2 in 5, 3 in 7, and 4 in 11).
    #[test]
    fn the_transform_id_of_the_state_selects_the_state_of_the_readers() {
        let state = |s: i32| transform_id_state(ApplyState(s)).0;
        assert_eq!([0, 1, 3, 4].map(state), [4; 4]);
        assert_eq!([2, 5, 6, 12, 13].map(state), [5; 5]);
        assert_eq!([7, 8, 9, 10].map(state), [7; 4]);
        assert_eq!(state(11), 11);
    }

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
