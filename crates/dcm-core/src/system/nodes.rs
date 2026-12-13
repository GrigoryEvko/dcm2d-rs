//! The nodes of a system: the geometry node, the dimension node, and the bond between them (notes sections
//! 23, 93.5, and 103).
//!
//! The original keeps each geometry in its own object, and the g node points to it (+208). The port keeps each
//! geometry in the arena `System::geometries`, and the g node holds its id. Each g node owns its geometry. A
//! `DCM2_radius_g_node` (0x35f530) owns a `DCM2_copy_geometry` with a link to the geometry of its parent
//! ([`Geometry::original`]). Each field gives its offset in the original.

use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{Linked, Links, NodeList};
use crate::model::status::TStatus;
use crate::model::view::TransformSlots;
use crate::resolve::s_index::SIndexCase;

/// The fixed state of a geometry node (g node +140): 0 fixed, 1 frozen, 2 free.
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct FixedState(pub i32);

impl FixedState {
    /// 0: the application fixed the node.
    pub const FIXED: Self = Self(0);
    /// 1: the application froze the node.
    pub const FROZEN: Self = Self(1);
    /// 2: the node is free. The full constructor (0x5e4ee0) writes it.
    pub const FREE: Self = Self(2);
}

/// The geometry of a geometry node: `DCM2_geometry` (constructor 0x5b3b60) and its point, line, and circle
/// subclasses.
///
/// Each geometry is an entry of the arena `System::geometries`. The type is not `Clone`. Two g nodes share a geometry
/// through its id, and a copy of the value does not get the changes of the other node.
#[derive(Debug)]
pub struct Geometry {
    /// The type (+24)
    pub kind: GeometryKind,
    /// The type bit (+28): `CSWTCH_1395[type]`
    pub type_bit: u32,
    /// The creation number (+36): the counter at manager globals +36 after its increment
    pub creation_number: i32,
    /// The application pointer (+40)
    pub app: AppPtr,
    /// `true` for an internal geometry (+32 is `!internal`). The frustum gate reads +32 bit 0.
    pub internal: bool,
    /// The bits 1 and 2 of +32 and the PGM frustum pointer +48: a geometry of slot 27 of the PGM interface asks the
    /// profile manager in place of the application (refer to [`crate::pgm::frustum`]). The test
    /// `DCM2_geometry_freedom::internal` (`+32 == 0`) is [`Self::internal_word`].
    pub pgm: crate::pgm::frustum::PgmBits,
    /// The five transform slots (+56 to +280) and the rigid concatenation (+336)
    pub slots: TransformSlots,
    /// The cached value that the last cache refresh read from the application (point +392, line base point
    /// +424 and direction +440, circle centre +424 and radius +440). `None` for a geometry with no cache
    /// (`DCM2_geometry_base`, or a plain `DCM2_geometry` when option 10000 is off).
    pub cached: Option<GeometryValue>,
    /// The flag word +372. The constructors of `DCM2_geometry` with a type (0x5b3b60, 0x5b3cc0, and 0x5b3e20) write
    /// the 16 bytes at 0xB99A00 into +368, thus +372 gets 1. The default constructor (0x5b3a30) writes 0. The
    /// constructor of `DCM2_geometry_base` (0x5b3850) does not write +368 thru +383. The port writes 1 also for the
    /// types of that class, which the slice does not have.
    /// Bit 0 makes `reset_for_compute` (0x5b4eb0) write the identity into the slot of the state 4, 5, or 8, and
    /// makes `transform_for_propagation_onto` (0x5bca70) copy the slot. The bits 1 to 3 hold the cached answer of
    /// `circle_allow_inversion` (`cache_allow_circle_inversion`, 0x5bb9e0), and the circle refresh with `all`
    /// clears them (0x5b88f0).
    pub flags_372: u32,
    /// The inversion flag word +376. `DCM2_geometry::inverted` (0x6637f0) reads bit 2, and
    /// `inverted_through_infinity` (0x663910) reads bit 3. The constructors write 0 (the 16 bytes at 0xB99A00).
    /// Each writer that sets a bit acts only on a circle: `DCM2_invert_circle` (0x4614b0), `DCM2_c_circle_circle`
    /// (0x2ed6f0), `DCM2_t_cp_pl_l` (0x2e7320), the circle position cache, `make_equivalent`, the constrained to
    /// excited solver, and `DCM2_gm_make_radii_equal`. The port has none of them, thus the word stays 0. The other
    /// writers (`set_stored_inverted`, `restore_transform`, and the resets) only copy or clear the bits.
    pub inversion_376: u32,
    /// The entry of the geometry positions cache of the PGM (+384, `set_cache_pointer` 0x825200): the index of the
    /// entry in `crate::pgm::positions::Caches::geometry`, or `None`. The constructors write null.
    pub position_cache: Option<u32>,
    /// The original of a `DCM2_copy_geometry` (+392, `set_original` 0x5bc2f0), or `None` for a geometry that is not a
    /// copy. A copy has no cached value of its own. It reads the value of its original with no transform, and then
    /// applies its own slots (`circle_centre` 0x5b7480, `circle_radius` 0x5b8a20, `value` 0x5b7520). Use
    /// `System::cached_value` for each read of the value.
    pub original: Option<Id<Geometry>>,
    /// `true` for the geometry of a part child: a plain `DCM2_geometry` (vtable 0xDDA6F8, copy constructor 0x5b4110).
    /// It has no cache: slot 175 (0x5b0630) and slot 176 (0x5b0620) do nothing, and each value read calls the
    /// application (`line_base_point` 0x5b71c0, `line_direction` 0x5b99e0). Thus [`Self::cached`] is `None`. Each
    /// read of the port goes into the read log (`construct::geometry::record_frustum_read`), and the system sends the
    /// callbacks of the log before its next callback. A `DCM2_copy_geometry` of a part child is also `true`: it reads
    /// through its original ([`Self::copy_of`]).
    pub frustum_reads: bool,
    /// The answers of the last read of the application (slot 175, `System::read_geometry`): for a line, the base point
    /// and the direction before `D3U_normalise`. `None` before the first read. The original keeps no such value. A
    /// part child has the application pointer of its parent, and the port reads the answers of the parent for each
    /// read of the child (`System::read_value`): the constructions of the port are pure functions, thus the callbacks
    /// come after the read, and `System::send_frustum_reads` makes sure that each answer is the same.
    pub answers: Option<GeometryValue>,
    /// The data of a `DCM2_linear_pattern` (type 16) or a `DCM2_circular_pattern` (type 17), +392 thru +439. `None`
    /// for each other geometry. Refer to [`super::patterns`].
    pub pattern: Option<super::patterns::PatternGeometry>,
    /// The data of a `DCM2_patt2d` (type 25), +392 thru +431. `None` for each other geometry. Refer to
    /// [`super::patterns::pattern_2d`].
    pub pattern_2d: Option<super::patterns::Pattern2dGeometry>,
    /// The data of a `DCM2_relative_transform` (type 26), +392 thru +451. `None` for each other geometry. Refer to
    /// [`super::relative_transform`].
    pub relative_transform: Option<super::relative_transform::RelativeTransformGeometry>,
    /// The data of a `DCM2_spline` (type 5) and of its `DCM2_spline_g_node_data`. `None` for each other geometry. Refer
    /// to [`super::spline`].
    pub spline: Option<Box<super::spline::SplineGeometry>>,
    /// The data of an offset curve (`DCM2_orig_offset_curve`, the types 18 thru 21, +392 thru +456). `None` for each
    /// other geometry. Refer to [`super::offset`].
    pub offset: Option<Box<super::offset::OffsetGeometry>>,
    /// The data of a `DCM2_conic` (type 6) and of its `DCM2_conic_g_node_data`. `None` for each other geometry. Refer
    /// to [`super::conic`].
    pub conic: Option<Box<super::conic::ConicGeometry>>,
    /// The data of a `DCM2_parametric` of the application (type 4). `None` for each other geometry. Refer to
    /// [`super::parametric`].
    pub parametric: Option<Box<super::parametric::ParametricGeometry>>,
    /// The fields of a `DCM2_copy_parametric` (the type 4, the copy of a curve of `DCM_add_copy_g`) after its
    /// `DCM2_parametric` part, which is in [`Self::parametric`]. `None` for each other geometry. Refer to
    /// [`super::copy`].
    pub copy_parametric: Option<Box<super::copy::CopyParametric>>,
}

impl Geometry {
    /// `DCM2_geometry_freedom::internal` (0x5b06f0 for the base class): the frustum word +32 is 0. A geometry of the
    /// PGM interface has a clear bit 0 ([`Self::internal`]) but the bit 1 or 2, thus it is not internal here. O(1).
    #[must_use]
    pub const fn internal_word(&self) -> bool {
        self.internal && self.pgm.is_clear()
    }

    /// Return `true` if a reader of the geometry asks the PGM frustum: the bit 0 of +32 is clear and the bit 1 is
    /// set (for example `DCM2_point::update_cached_value`, 0x5b8040). O(1).
    #[must_use]
    pub const fn reads_pgm_frustum(&self) -> bool {
        self.internal && self.pgm.frustum
    }

    /// Make the geometry of `make_geometry_data` (0x5e4750) for an application node of `add_g`.
    ///
    /// The point, the line, and the circle get their classes when `caching` (option 10000) is on: the cached
    /// point (0, 0), the line (0, 0) with the direction (1, 0), and the circle (0, 0) with the radius 1.0. The
    /// types 23, 24, and 15 and the other cases get no cache. The creation number is 0 until
    /// `set_creation_number` writes it.
    #[must_use]
    pub fn new(kind: GeometryKind, app: AppPtr, caching: bool) -> Self {
        use d3u::geom::Vec2;
        let cached = match kind {
            GeometryKind::POINT if caching => Some(GeometryValue::Point { position: Vec2::ZERO }),
            GeometryKind::LINE if caching => Some(GeometryValue::Line {
                point: Vec2::ZERO,
                direction: Vec2::new(1.0, 0.0),
            }),
            GeometryKind::CIRCLE if caching => Some(GeometryValue::Circle {
                centre: Vec2::ZERO,
                radius: 1.0,
            }),
            // `make_geometry_data` makes a `DCM2_ellipse` (0x43e210) for each value of option 10000.
            GeometryKind::ELLIPSE => Some(super::ellipse::START_VALUE),
            // A `DCM2_spline` (0x5dd720). Its data is in `Geometry::spline`.
            GeometryKind::SPLINE => Some(GeometryValue::Spline),
            // A `DCM2_conic` (0x306f40). Its data is in `Geometry::conic`.
            GeometryKind::CONIC => Some(GeometryValue::Conic),
            // A `DCM2_parametric` (0x7728d0). Its data is in `Geometry::parametric`.
            GeometryKind::PARAMETRIC => Some(GeometryValue::Parametric),
            _ => None,
        };
        Self {
            kind,
            type_bit: kind.type_bit(),
            creation_number: 0,
            app,
            internal: false,
            pgm: crate::pgm::frustum::PgmBits::default(),
            slots: TransformSlots::default(),
            cached,
            flags_372: 1,
            inversion_376: 0,
            position_cache: None,
            original: None,
            frustum_reads: false,
            answers: None,
            pattern: None,
            pattern_2d: None,
            relative_transform: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: None,
            copy_parametric: None,
        }
    }

    /// Make the geometry of a part child: the copy constructor `DCM2_geometry(const DCM2_geometry&)` (0x5b4110) of
    /// the geometry `parent` (slot 19 of the geometry of the parent, 0x797058).
    ///
    /// The constructor writes the type 23 with its bit, the identity slots, and +384 = 0. Then `base_copy` (0x5b1800)
    /// copies the type, the type bit, the frustum bits (+32), the application pointer (+40), the five transform
    /// slots, the flag word +372, and the inversion word +376, and it clears the rigid concatenation (+336, +344).
    /// Thus the copy is an application geometry with the frustum of the parent, and each value read calls the
    /// application ([`Self::frustum_reads`]). The copy has no cache and no answers ([`Self::answers`]). The creation
    /// number is 0 until the g node constructor writes it.
    #[must_use]
    pub fn part_copy_of(parent: &Self) -> Self {
        Self {
            kind: parent.kind,
            type_bit: parent.kind.type_bit(),
            creation_number: 0,
            app: parent.app,
            internal: parent.internal,
            pgm: parent.pgm,
            slots: TransformSlots {
                slots: parent.slots.slots,
                rigid: None,
                rigid_copy: None,
            },
            cached: None,
            flags_372: parent.flags_372,
            inversion_376: parent.inversion_376,
            position_cache: None,
            original: None,
            frustum_reads: true,
            answers: None,
            pattern: None,
            pattern_2d: None,
            relative_transform: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: None,
            copy_parametric: None,
        }
    }

    /// Make a `DCM2_copy_geometry` (0x1B0 bytes, constructor 0x5bc4e0) around the geometry `parent` with the id `id`.
    ///
    /// `DCM2_geometry::base_copy` (0x5b1800) copies the type, the type bit, the application pointer (+40), the five
    /// transform slots, the flag word +372, and the inversion word +376. It clears the rigid concatenation (+336,
    /// +344). Then the constructor writes +32 = 0, thus the copy has no frustum: [`Self::internal`] is `true`. Slot 6
    /// (`internal`, 0x5b06f0) of the copy gives the result of the original, refer to `System::geometry_internal`.
    /// The identity loop of the constructor runs only for a nested copy (+400), which a circle does not have. The
    /// creation number is 0 until `set_creation_number` writes it.
    ///
    /// A copy of a part child (or of a copy of a part child) has no cache: each value read of the copy goes to slots
    /// 51 and 52 of the original (0x5b7430, 0x5bcd40), and the original calls the application. Thus the copy gets
    /// [`Self::frustum_reads`] of `parent`.
    ///
    /// The original (+392) is slot 177 of `parent` (`set_original`): `parent` itself (0x5b0640), or the original of a
    /// copy (`DCM2_copy_geometry::original`, 0x5b06e0). Thus a copy of a copy points to the root geometry, and the
    /// erase of the copy between them does not affect it.
    #[must_use]
    pub fn copy_of(parent: &Self, id: Id<Self>) -> Self {
        Self {
            kind: parent.kind,
            type_bit: parent.kind.type_bit(),
            creation_number: 0,
            app: parent.app,
            internal: true,
            // `base_copy` copies +48, and the constructor clears the word +32.
            pgm: crate::pgm::frustum::PgmBits {
                pointer: parent.pgm.pointer,
                frustum: false,
                managed: false,
            },
            slots: TransformSlots {
                slots: parent.slots.slots,
                rigid: None,
                rigid_copy: None,
            },
            cached: None,
            flags_372: parent.flags_372,
            inversion_376: parent.inversion_376,
            position_cache: None,
            original: Some(parent.original.unwrap_or(id)),
            frustum_reads: parent.frustum_reads,
            answers: None,
            pattern: None,
            pattern_2d: None,
            relative_transform: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: None,
            copy_parametric: None,
        }
    }

    /// Return `true` if the type bit has a bit of 0xA703800 (not a geometry).
    #[must_use]
    pub const fn is_not_geometry(&self) -> bool {
        self.type_bit & 0x0A70_3800 != 0
    }

    /// Return `true` for an inverted circle: `DCM2_geometry::inverted` (0x6637f0), bit 2 of
    /// [`Self::inversion_376`].
    #[must_use]
    pub const fn inverted(&self) -> bool {
        self.inversion_376 & 4 != 0
    }

    /// `DCM2_geometry::just_inverted(last)` (0x663920): bit 2 of [`Self::inversion_376`] differs from bit 1 (for the
    /// last status 1, `inter`) or from bit 0 (for each other last status).
    #[must_use]
    pub const fn just_inverted(&self, inter: bool) -> bool {
        let stored = if inter {
            self.inversion_376 >> 1
        } else {
            self.inversion_376
        };
        (stored ^ (self.inversion_376 >> 2)) & 1 != 0
    }

    /// `DCM2_geometry::revert_inversion_flag()` (0x663710): for a circle (the type bits 0x404), bit 2 of
    /// [`Self::inversion_376`] gets the value of bit 1.
    pub const fn revert_inversion_flag(&mut self) {
        if self.type_bit & 0x404 != 0 {
            let word = self.inversion_376;
            self.inversion_376 = if word & 2 == 0 { word & !4 } else { word | 4 };
        }
    }

    /// `DCM2_geometry::toggle_inversion_flag()` (0x6636e0): for a circle (the type bits 0x404), bit 2 of
    /// [`Self::inversion_376`] changes its value.
    pub const fn toggle_inversion_flag(&mut self) {
        if self.type_bit & 0x404 != 0 {
            self.inversion_376 ^= 4;
        }
    }

    /// `DCM2_geometry::set_inverted_through_infinity(on)` (0x6638e0): for a circle (the type bits 0x404), bit 3 of
    /// [`Self::inversion_376`] becomes `on`.
    pub const fn set_inverted_through_infinity(&mut self, on: bool) {
        if self.type_bit & 0x404 != 0 {
            self.inversion_376 = if on {
                self.inversion_376 | 8
            } else {
                self.inversion_376 & !8
            };
        }
    }

    /// `DCM2_geometry::inverted_through_infinity()` (0x663910): bit 3 of [`Self::inversion_376`].
    #[must_use]
    pub const fn inverted_through_infinity(&self) -> bool {
        self.inversion_376 & 8 != 0
    }
}

/// Bit 3 of the g node flag word +492 ([`GNode::flags_492`]). `DCM2_g_node::unmovable` (0x5e6530) reads it: with the
/// bit, only a fixed node is unmovable.
pub const UNMOVABLE_IF_FIXED: u32 = 8;

/// The two counters of a bond list (+16 and +20). The h node constructor adds 1 to each (the qword at
/// 0xb90200).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct BondCounts(pub [i32; 2]);

/// A geometry node: `DCM2_g_node` (0x210 bytes, constructor 0x5e4ee0, `initialise` 0x5fa9b0).
#[derive(Debug)]
pub struct GNode {
    /// The list fields (+8, +16, +24)
    pub links: Links<GNode>,
    /// The geometry (+208): an id in the arena `System::geometries`.
    ///
    /// To read the geometry, use `System::geometry(g)`. To change it, use `System::geometry_mut(g)`. When a
    /// function holds `&mut` of the node and of its geometry at the same time, copy this id first. Then use
    /// `&mut self.g_nodes[g]` and `&mut self.geometries[id]`, which are two different fields of the system.
    ///
    /// Each g node owns its geometry, and `DCM2_g_node::erase` (0x5fb5b0) frees it. The geometry of a split child is
    /// a copy with a link to the geometry of the parent, thus the erase of the child frees only the copy.
    pub geometry: Id<Geometry>,
    /// The freedoms (+136): `DCM2_gm_degrees_of_freedom` in `set_degrees_of_freedom` and `initialise`
    pub freedoms: u32,
    /// The fixed state (+140)
    pub fixed: FixedState,
    /// The bond list (+168) and its counters
    pub bonds: Id<NodeList<Bond>>,
    /// The counters of the bond list (+168, its +16 and +20)
    pub bond_counts: BondCounts,
    /// The six t statuses (+216 to +236). `initialise` writes 2 into each.
    pub t_status: [TStatus; 6],
    /// The double heap key (+264)
    pub heap_key: f64,
    /// The depth (+272). −1 means none.
    pub depth: i32,
    /// The graph depth (+448): the depth of the first `DCM2_graph_depth_propagation` of the localised modes. The
    /// constructor (0x5e4ee0) and `initialise` (0x5fa9b0) write −1. Refer to [`super::depth_propagation`].
    pub graph_depth: i32,
    /// The key of the graph depth (+456): the measured distance from the root of the graph depth. The constructor
    /// and `initialise` write −1.0.
    pub graph_key: f64,
    /// The plan sequence number (+320). The constructor writes 0, and `initialise` −1.
    pub sequence: i32,
    /// The internal statuses of the s node (+72, +76, +80): `DCM2_node_status` values. The constructor writes
    /// 16 (`UNKNOWN`). The apply-transforms state selects one of them.
    pub s_status: [i32; 3],
    /// The current public status (+496), a `g_node_status`
    pub status: i32,
    /// The two previous public statuses (+500, +504)
    pub previous_status: [i32; 2],
    /// The under-defined bit set (+508). The constructor writes −1.
    pub underdefined: i32,
    /// The two previous under-defined bit sets (+512, +516). The constructor writes −1.
    pub previous_underdefined: [i32; 2],
    /// The application d list (`DCM2_g_node_origins` at +240): a vector with one entry for each d node, in the
    /// order of the adds
    pub app_d_nodes: Vec<Id<DNode>>,
    /// The high-level PGM d nodes of the application d list (`DCM2_g_node_origins` at +240): the loop dimensions whose
    /// edges have this g node (`DCM2_pgm_loop_d_node::update_edge_gnodes`, 0x828d00). The original keeps them in the
    /// vector of [`Self::app_d_nodes`]. No path of the port reads the order across the two kinds.
    pub app_pgm_nodes: Vec<Id<crate::pgm::loops::HighLevelD>>,
    /// The record of the resolving bias (+520, its +8): {kind, weight}, or `None`
    pub bias: Option<(i32, f64)>,
    /// The working record of the resolving bias (+520, its +16): `DCM2_resolving_bias::initialise` (0x8fc530)
    /// copies the record at +8 into it. `bias()` (0x8fc780) and `weight()` (0x8fc7a0) read it.
    pub active_bias: Option<(i32, f64)>,
    /// The flag word +488. `initialise` keeps only bit 19 (0x80000).
    pub flags: u32,
    /// The flag word +492. `initialise` clears bit 2, unless the last command of the partition is 4.
    pub flags_492: u32,
    /// The resolvable type code (+288). `initialise` writes 0.
    pub resolvable_type: i32,
    /// The array index (+312): `set_array_index`. `initialise` writes −1.
    pub array_index: i32,
    /// The value of the s index data (the 16-byte block at +256, its +0): `set_s_index_by_value`
    pub s_index: f64,
    /// The list of the radius bonds (+176): `None` until `verify_hr_list` (0x5e4450) makes it for the first r node
    pub radius_bonds: Option<Id<NodeList<RadiusBond>>>,
    /// The counters of the list of the radius bonds (+176, its +16 and +20). They stay 0 while the list is null.
    pub radius_bond_counts: BondCounts,
    /// The r nodes of the application v list (`DCM2_g_node_origins` at +240), in the order of the adds. The original
    /// keeps the d nodes and the r nodes in one vector (0x279380). The port keeps the r nodes here and the d nodes in
    /// [`Self::app_d_nodes`]. Each add takes the next number of one counter (manager +40) before it adds the node.
    /// Thus the order across the two kinds is the order of the creation numbers.
    pub app_r_nodes: Vec<Id<RNode>>,
    /// The integer of the node (`DCM2_node` +48) that `DCM2_global_data::reserve_ints` lends to one user at a time.
    /// `partition()` writes the partition number of the group here, and `move_partitioned` writes 0 again.
    /// `add_identicals` uses it as a counter and writes 0 at its end. `jiggle_resolved_list` writes the numerator of
    /// the jiggler into it, and `DCM2_g_node_list::reset_int` writes 0.
    pub number: i32,
    /// The walk flag of `partition()` (a bit of +32 that a `DCM2_flag` reserves): the flood fill has found the node
    pub walk: bool,
    /// The resolvable type of the set bonds (+292): `DCM2_g_node_data::resolvable` (0x90a110) writes 5
    pub set_bond_type: i32,
    /// The case of the s index data (the 16-byte block at +256, its +8). `DCM2_g_node::construct` (0x5e38d0)
    /// writes 2.
    pub s_index_case: SIndexCase,
    /// The root number of the node: `DCM2_g_node::root_number` (0x5e4430), that is `DCM2_roots::current` of the
    /// roots at +128. `DCM2_roots::calculate` (0x948440) writes it in the node resolve, and the compute reads it.
    /// With no support of an associated inequality, the roots have one combination and one root. Else the root of
    /// the current combination: refer to [`Self::root_combinations`]. `DCM2_roots::reset` (0x948130) in `initialise`
    /// writes 0.
    pub root_number: i32,
    /// The combinations of the roots at +128 for the supports with an associated inequality: the
    /// `DCM2_support_h_nodes` object (+8), the vector of the roots (+16), and the current index (+40). `None` is the
    /// byte +48 of `DCM2_roots` (no inequality support). `root_number` is the root of the current index.
    pub root_combinations: Option<Box<crate::system::root_combinations::RootCombinations>>,
    /// The change mark (+316): 0 "changed until `re_evaluate`", 1 "changed until `evaluate`", or 2 "no change". The
    /// constructor writes 2 (the qword at +312), and `initialise` does not write it. Only `changed()` (task K.4)
    /// writes 0 or 1. Refer to [`super::changes`].
    pub changed: i32,
    /// The identity class (+144): `prune_identity` (0x632cd0) gives each point, line, and circle of main a class
    /// number from 1. The nodes that identity bonds connect have the same class. The constructor writes 0.
    pub identity_class: i32,
    /// The equivalence classes (+148 to +163): the parallel class (+148), the concentric class (+152), the equal
    /// radius class (+156), and the distance class (+160). `reset_equivalence_classes` (0x5e82e0) writes 0 into
    /// the four, and `partition_geometry` (0x493ac0) writes them.
    pub classes: [i32; 4],
    /// The two stored internal statuses of the s node: the initial status (+84) and the intermediate status (+88).
    /// The s node constructor writes 16. `set_status_slots_from_current` (0x9d6530) and `set_statuses_from_current`
    /// (0x9d6ae0) write the status of the state into the two, and `inter_eq_current` (0x5de6c0) writes +72 into +88.
    /// `toggle_status` (0x5de5a0) exchanges +84 with the status of the state, and `toggle_to_inter_status`
    /// (0x5de640) exchanges +88 with it.
    pub stored_status: [i32; 2],
    /// The drag data (+328): `init_drag` (0x42ec50) makes it, and `initialise` (0x5fa9b0) and `clean_up` (0x5fb440)
    /// delete it
    pub drag: Option<super::drag_plan::DragData>,
    /// The parent of a split child (`DCM2_radius_g_node` +528, `radius_only_partner` 0x35c870, `DCM2_angular_g_node`
    /// +528, `position_only_partner` 0x35c7e0, and `DCM2_position_g_node` +528, `position_only_partner` 0x35c840), or
    /// `None` for a node that is not a split child. Only the child holds the link: the parent has no list of its
    /// children. [`Self::angular`] and [`Self::position`] tell the three classes apart.
    pub original: Option<Id<GNode>>,
    /// The data of a `DCM2_chain_g_node` (type 22, +528 thru +575). `None` for each other node.
    pub chain: Option<Box<super::chain::ChainData>>,
    /// The chains of a member (+248): `DCM2_g_node::add_to_chains` (0x2d94b0) appends each chain. The original keeps
    /// a null-terminated array. `DCM2_g_node::clean_up` (0x5fb440) of a node that it does not erase calls
    /// `remove_chains` (0x2d98a0), which frees the array. `initialise` (0x5fa9b0) does not write +248, and
    /// `remove_from_chains` (0x2d9810) has no caller.
    pub chains: Vec<Id<GNode>>,
    /// The computing object (+304): `DCM2_g_node::set_computing_object` (0x5e53a0). A member of a resolved chain
    /// holds its chain. The constructor of a `DCM2_numerical_g_node` (0x360200) writes the numeric node into each
    /// member of its subdiagram. `None` for a plain node.
    pub computing_object: Option<Id<GNode>>,
    /// The subdiagram of a `DCM2_numerical_g_node` (+528), or `None` for a node of a different class. The node owns
    /// the subdiagram. Refer to [`crate::numeric::node`].
    pub subdiagram: Option<Box<crate::numeric::subdiagram::Subdiagram>>,
    /// The data of a `DCM2_resolved_set` (type 23, +528 thru +559). `None` for each other node.
    ///
    /// TODO(task X.3): `chain`, `subdiagram`, and `set` hold the data of three subclasses at the same offset +528, and
    /// a node has a maximum of one of them. Replace the three fields with one enum of the class data.
    pub set: Option<Box<super::sets::resolved::SetData>>,
    /// The data of a `DCM2_variable_g_node` (type 13, 0x238 bytes, +528 thru +567). `None` for each other node. The
    /// enum of TODO(task X.3) also replaces this field.
    pub variable: Option<Box<super::chain::VariableData>>,
    /// The parent of a part child (`DCM2_part_g_node` +528, slot 316 `part_parent` 0x7974e0), or `None` for a node
    /// that is not a part child. Slot 316 of each other node gives the node itself (0x277730). Refer to
    /// [`super::partition`] for the part children.
    pub part_parent: Option<Id<GNode>>,
    /// The part children of a parent (`DCM2_part_child_data` at +352): `add` (0x797130) appends a child, and `remove`
    /// (0x797220) takes the first child. Empty for a node with no part child.
    pub part_children: Vec<Id<GNode>>,
    /// The data of a star g node (`DCM2_star_node`, type 15, +528 thru +559), or `None` for each other node. Refer to
    /// [`super::star`].
    pub star: Option<Box<super::star::StarData>>,
    /// The data of an equal size g node (`DCM2_equal_size`, +528 thru +561), or `None` for each other node. Refer to
    /// [`super::equal_distance`].
    pub equal_size: Option<Box<super::equal_distance::EqualSize>>,
    /// The data of a rigid star g node (`DCM2_rigid_star_node`, +552), or `None` for each other node. Refer to
    /// [`super::rigid_star`].
    pub rigid_star: Option<super::rigid_star::RigidStarData>,
    /// The data of a symmetric pair g node (`DCM2_symmetric_pair`, +528 thru +561), or `None` for each other node.
    /// Refer to [`super::symmetric_pair`].
    pub symmetric_pair: Option<Box<super::symmetric_pair::SymmetricPairData>>,
    /// The data of an equally local pair g node (`DCM2_equally_local_pair`, +528 thru +583), or `None` for each other
    /// node. Refer to [`super::compute::local_pair`].
    pub equally_local_pair: Option<Box<super::compute::local_pair::EquallyLocalPairData>>,
    /// The data of a public variable (a v node of `DCM_add_v`, `DCM_add_vd`, or `DCM_add_vr`): a
    /// `DCM2_variable_g_node` with an application pointer. `None` for each other node, also for the variable of a
    /// chain ([`Self::variable`]). Refer to [`super::variables`].
    pub public_variable: Option<Box<super::variables::PublicVariable>>,
    /// The data of a `DCM2_rho_variable_g_node` (0x240 bytes, constructor 0x92cd90): the internal variable of the rho of
    /// a conic. `None` for each other node. Refer to [`super::conic_process`].
    pub rho_variable: Option<Box<super::conic_process::RhoVariable>>,
    /// The data of a pattern node (`DCM2_linear_pattern_node` or `DCM2_circular_pattern_node`, +528 thru +575), or
    /// `None` for each other node. Refer to [`super::patterns`].
    pub pattern: Option<Box<super::patterns::PatternData>>,
    /// The g nodes of the application g list (`DCM2_g_node_origins` at +240): the pattern nodes of this reference, in
    /// the order of the adds (slot 154, `add_application_g_node` 0x5e7270). The original keeps them in one vector with
    /// [`Self::app_d_nodes`] and [`Self::app_r_nodes`].
    pub app_g_nodes: Vec<Id<GNode>>,
    /// The circle of a concentric point: the object `DCM2_ig_concentric_point` at +336 and its +8, which
    /// `DCM2_new_internal_point` (0x662d10) writes. `None` for each other node. Refer to [`super::drag_circle`].
    pub concentric_circle: Option<Id<GNode>>,
    /// The data of a 2D pattern node (`DCM2_patt2d_g_node`, +528 thru +559), or `None` for each other node. Refer to
    /// [`super::patterns::pattern_2d`].
    pub pattern_2d: Option<Box<super::patterns::Pattern2dData>>,
    /// The data of a relative transform node (`DCM2_relative_transform_node`, +528 thru +555), or `None` for each other
    /// node: `relative_transform_node` (slot 152, 0x94d3c0) gives the node only for this class. Refer to
    /// [`super::relative_transform`].
    pub relative_transform: Option<Box<super::relative_transform::RelativeTransformData>>,
    /// The data of a `DCM2_angular_g_node` (+536 and +544), the split child of `split_angular` (0x902220), or `None`
    /// for each other node. The parent of the child (+528) is [`Self::original`]. Refer to
    /// [`super::resolve::split_angular`].
    pub angular: Option<Box<super::resolve::split_angular::AngularData>>,
    /// The object `DCM2_ig_dir_dist_line` at +336 of a line of a directed distance construction, or `None` for each
    /// other node. Refer to [`super::directed`].
    pub dir_dist_line: Option<super::directed::DirDistLine>,
    /// The object `DCM2_ig_arc_length_line` at +336 of a line of the construction of an arc length d node, or `None`
    /// for each other node. Refer to [`super::arc_length`].
    pub arc_length_line: Option<super::arc_length::ArcLengthLine>,
    /// The object `DCM2_ig_pp_line` (vtable 0xd96b80) at +336 of a line through two points of
    /// `DCM2_new_internal_pp_line` (0x662b50): the two points (+8 and +16), or `None` for each other node. Refer to
    /// the module `equal_distance_rectangle`.
    pub pp_line: Option<[Id<GNode>; 2]>,
    /// The object `DCM2_ig_normal_point` or `DCM2_ig_normal_line` at +336 of a point or a line of the construction of
    /// a normal d node, or `None` for each other node. Refer to [`super::normal`].
    pub normal_ig: Option<super::normal::NormalIg>,
    /// The pp alignment class (+164) of `DCM2_pp_alignment_handler`: a multiple of 4 for the class, plus the rotation
    /// in quarter turns. The constructor (0x5e4ee0, the qword +160 at 0x5e505a) writes 0. Refer to
    /// [`super::pp_alignment`].
    pub pp_class: i32,
    /// The data of a `DCM2_radius_freedom` (0x228 bytes, constructor 0x940fb0, vtable 0xe10570, +528 thru +549), or
    /// `None` for each other node. Refer to [`super::radius_freedom`].
    pub radius_freedom: Option<Box<super::radius_freedom::RadiusFreedomData>>,
    /// The data of a ladder resolved set (`DCM2_ladder_resolved_set`, +528 thru +559), or `None` for each other node.
    /// Refer to [`super::sets::ladder_set`].
    pub ladder_set: Option<Box<super::sets::ladder_set::LadderSetData>>,
    /// The data of a `DCM2_position_g_node` (+536), the split child of `split_position` (0x9029b0), or `None` for each
    /// other node. The parent of the child (+528) is [`Self::original`]. Refer to
    /// [`super::resolve::split_position`].
    pub position: Option<super::resolve::split_position::PositionData>,
    /// The subdiagram of a `DCM2_part_od_sub_g_node` (+528), or `None` for each other node. The class has the base
    /// `get_subdiagram` (slot 125) and the base `numerical_g_node` (slot 124), thus the port keeps the subdiagram
    /// apart from [`Self::subdiagram`]. Refer to [`crate::numeric::part_od`].
    pub part_od: Option<Box<crate::numeric::subdiagram::Subdiagram>>,
    /// The data of a `DCM2_d_scalable_g_node` (0x238 bytes, vtable 0xdb1c98), or `None` for each other node. Refer to
    /// [`super::decomposition::scalable_node`].
    pub scalable: Option<super::decomposition::scalable_node::ScalableData>,
    /// The data of a `DCM2_affine_g_node` (0x240 bytes, vtable 0xdb3408), or `None` for each other node. Refer to
    /// [`super::decomposition::affine_node`].
    pub affine: Option<super::decomposition::affine_node::AffineData>,
    /// The parent of an offset node: `DCM2_offset_g_node_data` (vtable 0xdf9c78) +32, which `add_offset_g` (0x76a2d0)
    /// writes. `None` for each other node. Refer to [`super::offset`].
    pub offset_parent: Option<Id<GNode>>,
    /// The offset nodes of a parent: the `DCM2_offset_ref_list` at +192, in the order of `add_offset` (0x76a210).
    /// Empty for a node with no offset.
    pub offsets: Vec<Id<GNode>>,
    /// The data of a set g node of the application (`DCM2_set_g_node` and its subclasses, the types 7 thru 10), or
    /// `None` for each other node. Refer to [`super::set_node`].
    pub app_set: Option<Box<super::set_node::SetNodeData>>,
    /// The set of the application that the node is a member of: `my_original_set` (0x5e3d20), the field +8 of the
    /// origins (+240), which is also the field +24 of the node data (+120). `DCM2_g_node::move_to_set` (0x5fc060)
    /// writes it. The node stays a member also when a solve moves it out of the member list.
    pub original_set: Option<Id<GNode>>,
    /// The original of a `DCM2_copy_g_node` (0x218 bytes, vtable 0xda8150): the field +528, which slot 302
    /// (`copy_parent`, 0x31d2b0) gives. `None` for each other node. Refer to [`super::copy`].
    pub copy_of: Option<Id<GNode>>,
    /// The copies of an original: the `DCM2_copy_ref_node` objects of the list +200, in the order of their adds.
    /// `DCM2_g_node::add_copy` (0x31d820) puts each new node at the head of the list. Empty for a node with no copy.
    pub copies: Vec<Id<GNode>>,
    /// The data of a hub g node of a PGM loop dimension (`DCM2_pgm_loop_hub_g_node` or `DCM2_pgm_centroid_hub_g_node`,
    /// the type 24, +528 thru +679), or `None` for each other node. Refer to [`crate::pgm::hub`].
    pub pgm_hub: Option<Box<crate::pgm::hub::HubData>>,
    /// The original of a `DCM2_ds_g_node` (vtable 0xdd6ae8): the field +528, which slot 191 (`master_gnode`,
    /// 0x599270) gives. Only the copies of a dependee solver have it. Refer to [`super::dependee_solver`].
    pub ds_master: Option<Id<GNode>>,
    /// The dependee solver of the node (+368): `DCM2_g_node::initialise_dependee_solver` (0x35a660) makes it for a
    /// hub. Refer to [`super::dependee_solver`].
    pub dependee_solver: Option<Id<super::dependee_solver::DependeeSolver>>,
    /// The data of a t node (`DCM2_t_node` and its subclasses, the type 27, +528 thru +624), or `None` for each other
    /// node. Refer to [`super::t_nodes`].
    pub t_node: Option<Box<super::t_nodes::TNodeData>>,
    /// The llt nodes of a curve (the list +400, which `verify_llt_on_g_list`, 0xafd980, makes for the first one), the
    /// newest first: the constructor of `DCM2_llt_node` (0xb01160) puts each new node at the head. Empty for a node
    /// with no llt node.
    pub llt_nodes: Vec<Id<GNode>>,
    /// The data of a value g node (`DCM2_value_g_node` and its subclasses, the type 13, +528 thru +575), or `None` for
    /// each other node. Refer to [`super::value_nodes`].
    pub value_node: Option<Box<super::value_nodes::ValueNodeData>>,
}

impl GNode {
    /// Make a node: the full constructor 0x5e4ee0 with the arguments of `add_g`. `geometry` is the id of the geometry
    /// in the arena, and `kind` is its type. The caller puts the node at the head of its list and writes the creation
    /// number.
    ///
    /// Use `System::insert_g_node` for a node with a new geometry.
    #[must_use]
    pub(crate) fn new(geometry: Id<Geometry>, kind: GeometryKind, bonds: Id<NodeList<Bond>>) -> Self {
        Self {
            links: Links::default(),
            freedoms: kind.freedoms(),
            geometry,
            fixed: FixedState::FREE,
            bonds,
            bond_counts: BondCounts::default(),
            t_status: [TStatus::Exact; 6],
            heap_key: 0.0,
            depth: -1,
            graph_depth: -1,
            graph_key: -1.0,
            sequence: 0,
            s_status: [16; 3],
            status: 0,
            previous_status: [0, 0],
            underdefined: -1,
            previous_underdefined: [-1, -1],
            app_d_nodes: Vec::new(),
            app_pgm_nodes: Vec::new(),
            bias: None,
            active_bias: None,
            flags: 0,
            flags_492: 0,
            resolvable_type: 0,
            array_index: -1,
            s_index: 0.0,
            radius_bonds: None,
            radius_bond_counts: BondCounts::default(),
            app_r_nodes: Vec::new(),
            number: 0,
            walk: false,
            set_bond_type: 0,
            s_index_case: SIndexCase::ZERO,
            root_number: 0,
            root_combinations: None,
            changed: super::changes::NO_CHANGE,
            identity_class: 0,
            classes: [0; 4],
            stored_status: [16; 2],
            drag: None,
            original: None,
            chain: None,
            chains: Vec::new(),
            computing_object: None,
            subdiagram: None,
            set: None,
            variable: None,
            part_parent: None,
            part_children: Vec::new(),
            star: None,
            equal_size: None,
            rigid_star: None,
            symmetric_pair: None,
            equally_local_pair: None,
            public_variable: None,
            rho_variable: None,
            pattern: None,
            app_g_nodes: Vec::new(),
            concentric_circle: None,
            pattern_2d: None,
            relative_transform: None,
            angular: None,
            dir_dist_line: None,
            arc_length_line: None,
            pp_line: None,
            normal_ig: None,
            pp_class: 0,
            radius_freedom: None,
            ladder_set: None,
            position: None,
            part_od: None,
            scalable: None,
            affine: None,
            offset_parent: None,
            offsets: Vec::new(),
            app_set: None,
            original_set: None,
            copy_of: None,
            copies: Vec::new(),
            pgm_hub: None,
            ds_master: None,
            dependee_solver: None,
            t_node: None,
            llt_nodes: Vec::new(),
            value_node: None,
        }
    }

    /// `true` for a `DCM2_radius_g_node`, the split child of `split_radius` (0x902ac0): a node with a parent
    /// ([`Self::original`]) that is not an angular child and not a position child. O(1).
    #[must_use]
    pub const fn radius_child(&self) -> bool {
        self.original.is_some() && self.angular.is_none() && self.position.is_none()
    }
}

impl Linked for GNode {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// A dimension node: `DCM2_d_node` (0x138 bytes, constructor 0x405980).
#[derive(Debug)]
pub struct DNode {
    /// The list fields (+8, +16, +24)
    pub links: Links<DNode>,
    /// The application pointer
    pub app: AppPtr,
    /// The data of the constraint (+112)
    pub data: DimensionData,
    /// The two bonds (+120 is the first h node, and its +64 is the second one)
    pub bonds: [Id<Bond>; 2],
    /// The constraint type (+236)
    pub kind: ConstraintKind,
    /// The rows (+248): `set_n_constraints` writes it
    pub rows: i32,
    /// The creation number (`DCM2_v_node` +148): the counter at manager globals +40 after its increment
    pub creation_number: i32,
    /// The internal statuses of the s node (+72, +76, +80). The constructor writes 16 (`UNKNOWN`).
    pub s_status: [i32; 3],
    /// The help point class (+280): `classify_help_point_type`
    pub help_point_class: i32,
    /// The property bits (+284): `just_constructed`. The constructor writes −1.
    pub properties: i32,
    /// The flag word (+296) of notes section 23
    pub flags: u32,
    /// The rigidity bit (v node +232 bit 0): `set_rigidity`
    pub rigid: bool,
    /// The public status (`DCM2_v_node` +216), a `d_node_status`. The constructor writes 0.
    pub status: i32,
    /// The two previous public statuses (+220, +224)
    pub previous_status: [i32; 2],
    /// The integer of the node (+48): the partition number that `partition()` writes, as for [`GNode::number`]
    pub number: i32,
    /// The walk flag of `partition()` (a bit of +32), as for [`GNode::walk`]
    pub walk: bool,
    /// The circle roots of chirality 0 and 1 (+240, +244): `circle_root(0)` and `circle_root(1)`. The constructor
    /// writes 0.
    pub circle_roots: [i32; 2],
    /// The change mark (`DCM2_v_node` +144), with the values of [`GNode::changed`]. The v node constructor (0xb85ef0)
    /// writes 2 (the qword at +144), and `initialise` does not write it.
    pub changed: i32,
    /// Bit 6 (0x40) of the v node flag word +228: `DCM2_d_node::set_unusable_status` (0x4133d0) sets it.
    /// `DCM2_v_node::activate` (0xb85610) and `DCM2_v_node::initialise` (0xb85c00) clear it. A d node with the bit
    /// gets no second test in `passify_unusable_dimensions` (0x6305b0).
    pub unusable: bool,
    /// Bit 0 of the v node flag word +228: the d node depends on an inequality.
    /// `DCM2_variable_g_node::propagate_depends_on_inequality` (0xb7f250) sets it, and `DCM2_v_node::initialise`
    /// (0xb85c00) clears it. `DCM2_resolving_util::any_inequalities` (0x923b50) reads it.
    pub depends_on_inequality: bool,
    /// The two stored internal statuses (+84, +88), as for [`GNode::stored_status`]. The v node constructor
    /// (0xb85ef0) writes 16, and `DCM2_v_node::initialise` (0xb85c00) writes the status of the state before it
    /// writes the status 1. `DCM2_v_node::toggle_status` (0xb860b0) and `toggle_to_inter_status` (0xb86100) exchange
    /// them with the status of the state.
    pub stored_status: [i32; 2],
    /// Bit 1 (0x2) of the v node flag word +228: the end of `DCM2_subdiagram::resolvable` (0xaca400) sets it for a
    /// v record with the representative status 0, in the states 1 and 3
    pub no_status: bool,
    /// The third and the fourth geometry of a d node with three or four geometries. Each one has a
    /// `DCM2_hx_node` (0x61f070) in the list +432 of its g node, not a bond. SYMMETRIC (9) keeps g3 at +312 and its
    /// hx node at +304. MIDPOINT (14) keeps g3 at +320. EQUAL_DISTANCE (13) keeps g3 and g4 at +312 and +320, and
    /// their hx nodes at +304 and +360. A d node with two geometries has `[None, None]`
    pub extra: [Option<Id<GNode>>; 2],
    /// The internal dimension data of EQUAL_DISTANCE (13) between g3 and g4 (+328): the constructor
    /// `DCM2_equal_dimension_d_node` (0x462720) makes it with `new_dd_from_hps` (0x405580). Other d nodes have
    /// `None`
    pub internal: Option<Box<DimensionData>>,
    /// The star g node of a MIDPOINT (14) d node (`DCM2_midpoint_d_node` +312, slot 285 `midpt_star`) or of a
    /// SYMMETRIC (9) d node (+320, slot 288 `symmetry_star`). Slot 89 (`prepare_for_resolve`) makes the star. Each
    /// other d node has `None`. A star d node finds its star through the g node of its second bond.
    pub star: Option<Id<GNode>>,
    /// The equal link: the equal size and the internal distances of an EQUAL_DISTANCE (13) d node after slot 89
    /// (+336, +344, +352), or the equal distance handler (+288) of an internal distance. Each other d node has
    /// `None`. Refer to [`super::equal_distance`].
    pub equal: Option<super::equal_distance::EqualLink>,
    /// The part of the d node in the construction of a directed distance (+272 of the original DISTANCE, +312 thru
    /// +328 of the internal nodes), or `None` for each other d node. Refer to [`super::directed`].
    pub directed_class: Option<super::directed::DirectedClass>,
    /// The part of the d node in a NORMAL constraint: a `DCM2_normal_d_node` (vtable 0xdf9000, the NORMAL of `add_d`)
    /// or one of its `DCM2_normal_support_d_node` nodes (vtable 0xdba9c0). Each other d node has `None`. Refer to
    /// [`super::normal`].
    pub normal: Option<super::normal::NormalPart>,
    /// The fields of a `DCM2_equal_derivative_d_node` (vtable 0xdbf128, the types 19 thru 22 and 36 of `add_d`), or
    /// `None` for a d node of a different class. Refer to [`super::equal_derivative`].
    pub equal_derivative: Option<super::equal_derivative::EqualDerivativeClass>,
    /// The fields of a `DCM2_t_d_node` (vtable 0xe23848) and of its subclass `DCM2_t_curve_length_d_node` (vtable
    /// 0xe22dc0): a d node with its two bonds on two t nodes. The curve (+312) is in [`Self::extra`] with its hx node
    /// (+304). `None` for a d node of a different class. Refer to [`super::t_nodes`].
    pub t_d: Option<super::t_nodes::TDNodeClass>,
    /// The fields of a `DCM2_application_equal_t_node` (vtable 0xe26e48): the EQUAL_T (72) of `DCM_add_dp` between two
    /// t parameter nodes. `None` for a d node of a different class. Refer to [`super::t_nodes::AppEqualT`].
    pub app_equal_t: Option<super::t_nodes::AppEqualT>,
    /// The fields of a `DCM2_ted_d_node` (vtable 0xe242d0): the d node between a geometry with no t node and the
    /// scalar value g node of a `DCM2_t_equal_derivative_d_node`. `None` for a d node of a different class. Refer to
    /// [`super::t_nodes::TedDNodeClass`].
    pub ted: Option<super::t_nodes::TedDNodeClass>,
}

impl Linked for DNode {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// A bond: `DCM2_h_node` (0x60 bytes, constructor 0x61dae0). Each dimension node has one bond for each end, in
/// the bond list of the geometry node of that end.
#[derive(Debug)]
pub struct Bond {
    /// The list fields: the list is the bond list of the geometry node (g node +168)
    pub links: Links<Bond>,
    /// The geometry node of the bond list (the list +24 in the original)
    pub g_node: Id<GNode>,
    /// The dimension node (+56)
    pub d_node: Id<DNode>,
    /// The other bond of the same dimension node (+64)
    pub pair: Option<Id<Bond>>,
    /// The passive state (+52): `DCM2_h_node::passify` (0x61db80) writes 1, and `activate` (0x61dbf0) writes 0.
    /// A passive bond is after the active bonds of its list, and the active count (+16) does not count it.
    pub passive: bool,
    /// The integer of the node (+48). The node constructor (0x730330) writes 0. Only the backdoors of the module
    /// `list_ints` read and write it.
    pub number: i32,
    /// The t node of the bond (+80): `DCM2_h_node::make_t_node` (0xafd100) writes it, and `DCM2_t_node::erase`
    /// (0xb02470) writes `None`. The constructor (0x61dae0) writes null. Refer to [`super::t_nodes`].
    pub t_node: Option<Id<GNode>>,
}

impl Linked for Bond {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// A radius node: `DCM2_r_node` (0x100 bytes, constructor 0x9401d0, vtable 0xe0fa80). It holds a constraint on
/// one geometry, for example `DCM_RADIUS`, and comes from `DCM_add_r`.
#[derive(Debug)]
pub struct RNode {
    /// The list fields (+8, +16, +24): the list is the radius list of the partition (+160)
    pub links: Links<RNode>,
    /// The application pointer (the dimension data +24)
    pub app: AppPtr,
    /// The data of the constraint (+112). It has one end, thus no half space and no normal alignment.
    pub data: DimensionData,
    /// The radius bond (+120): the `DCM2_hr_node` in the list at g node +176
    pub bond: Id<RadiusBond>,
    /// The constraint type (+236)
    pub kind: ConstraintKind,
    /// The geometry node of the constraint (+240)
    pub g_node: Id<GNode>,
    /// The creation number (`DCM2_v_node` +148): the counter at manager globals +40 after its increment
    pub creation_number: i32,
    /// The internal statuses of the s node (+72, +76, +80). The constructor writes 16 (`UNKNOWN`).
    pub s_status: [i32; 3],
    /// The rigidity bit (v node +232 bit 0): `set_rigidity`
    pub rigid: bool,
    /// The public status (`DCM2_v_node` +216), a `d_node_status`. The constructor writes 0.
    pub status: i32,
    /// The two previous public statuses (+220, +224)
    pub previous_status: [i32; 2],
    /// The change mark (`DCM2_v_node` +144), as for [`DNode::changed`]. The v node constructor writes 2.
    pub changed: i32,
    /// The integer of the node (+48): the partition number that `partition()` writes, as for [`GNode::number`]
    pub number: i32,
    /// The walk flag of `partition()` (a bit of +32), as for [`GNode::walk`]
    pub walk: bool,
    /// The two stored internal statuses (+84, +88), as for [`DNode::stored_status`]
    pub stored_status: [i32; 2],
    /// Bit 1 of the dword +248: `DCM2_r_node::drag_construction` (slot 88). `set_drag_radius` (0x4329a0) sets it on
    /// the r node of a radius drag, and `DCM2_r_node::initialise` (0x943780) clears the dword. `DCM2_r_node::satisfied`
    /// (0x93fc50) reads it.
    pub drag_construction: bool,
    /// Bit 0 of the dword +248: `DCM2_r_node_list::set_fully_incremental` (0x72ecb0) sets it on each r node of the
    /// radius list, and `DCM2_r_node::initialise` (0x943780) clears the dword. `DCM2_lock_r_node::initialise`
    /// (0x943c40) does not clear it. `DCM_last_evaluation_type_r` (0x6970d0) reads it.
    pub fully_incremental: bool,
    /// The fields of a lock r node (`DCM2_lock_r_node`, the types 32 to 34), or `None` for each other r node
    pub lock: Option<LockData>,
    /// The original DISTANCE (+256) of a `DCM2_directed_r_node` (0x108 bytes, vtable 0xe110f8), the PATTERN_VALUE of
    /// a dd alignment that `make_directed_r` (0x3bdac0) makes. `None` for each other r node.
    pub directed: Option<Id<DNode>>,
    /// The fields of a `DCM2_renormalise_r_node` (0x110 bytes, constructor 0x940a80, vtable 0xe0fff8), or `None` for
    /// each other r node. Refer to [`super::radius_freedom`].
    pub renormalise: Option<super::radius_freedom::Renormalise>,
    /// The public variable of the cf node at +128 (`DCM2_v_node::variable_g`), from `DCM_add_vr`, or `None`
    pub variable: Option<Id<GNode>>,
    /// Bit 0 of the v node flag word +228: the r node depends on an inequality, as [`DNode::depends_on_inequality`].
    /// `DCM2_g_node::internally_resolvable` (0x8fee40) reads it
    pub depends_on_inequality: bool,
    /// The fields of a `DCM2_int_patt_val_r_node` (0x120 bytes, constructor 0x7aa0d0, vtable 0xe02f58), or `None` for
    /// each other r node. Refer to [`super::patterns::IntPattVal`].
    pub int_patt_val: Option<super::patterns::IntPattVal>,
    /// The fields of a `DCM2_conic_circular_r_node` (0x110 bytes, constructor 0x9428e0, vtable 0xe11be8), the type 37
    /// (`DCM_CONIC_CIRCULAR`), or `None` for each other r node
    pub conic_circular: Option<ConicCircular>,
}

/// The fields of a `DCM2_conic_circular_r_node` (the type 37): the internal nodes that
/// `pre_process_circular` (0x944070) makes. The constructor and `clean_up` (0x943a40) write null into both.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ConicCircular {
    /// The e node of the `DCM2_conic_circular_rho_equation` (+256)
    pub equation: Option<Id<super::e_node::ENode>>,
    /// The internal MIDPOINT d node of the three control points (+264)
    pub midpoint: Option<Id<DNode>>,
}

impl RNode {
    /// `fixing()` (slot 155): `DCM2_r_node::fixing` (0x287ac0) gives `false`. `DCM2_lock_r_node::fixing` (0x92cbb0)
    /// gives the byte +252, which `lock_whole` (0x941fd0) sets when it fixes or freezes the geometry.
    #[must_use]
    pub const fn fixing(&self) -> bool {
        match self.lock {
            Some(lock) => lock.fixing,
            None => false,
        }
    }
}

/// The fields of a lock r node: `DCM2_lock_r_node` (0x118 bytes, constructor 0x941e70, vtable 0xe11670). The
/// constructor writes 0 into all of them.
///
/// A lock r node is an r node of the type 32 (`DCM_LOCK_WHOLE`), 33 (`DCM_LOCK_CENTRE`), or 34
/// (`DCM_LOCK_DIRECTION`). Its `prepare_for_resolve` (slot 89, 0x942f10) changes the lock into an internal fixed
/// geometry and an internal constraint, or it fixes the geometry.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct LockData {
    /// The byte +252: the lock fixed or froze its geometry (`lock_whole`, 0x941fd0)
    pub fixing: bool,
    /// The qword +256: the internal constraint of `lock_centre` (0x942160) or `lock_direction` (0x942240), in the
    /// system dimension list (+144). `clean_up` (0x943aa0) writes null.
    pub constraint: Option<Id<DNode>>,
    /// The qword +264: the internal r node of `lock_whole` (0x941fd0), in the system radius list (+152).
    /// `clean_up` (0x943aa0) writes null.
    pub internal: Option<Id<RNode>>,
    /// The byte +272: `lock_whole` freezes the geometry (slot 91) and does not fix it (slot 86)
    pub freeze: bool,
}

impl Linked for RNode {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// A node with dimension data: `DCM2_v_node`, the base class of the d node and the r node.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum VNode {
    /// A dimension node from `add_d`
    D(Id<DNode>),
    /// A radius node from `add_r`
    R(Id<RNode>),
}

/// A radius bond: `DCM2_hr_node` (0x40 bytes, constructor 0x61e050). Each r node has one, in the list at g node
/// +176 of its geometry node.
#[derive(Debug)]
pub struct RadiusBond {
    /// The list fields: the list is the list of the radius bonds of the geometry node (g node +176)
    pub links: Links<RadiusBond>,
    /// The geometry node of the list (the list +24 in the original)
    pub g_node: Id<GNode>,
    /// The r node (+56): `DCM2_hr_node::radius_node`
    pub r_node: Id<RNode>,
    /// The dword +52: 1 after `DCM2_hr_node::passify` (0x61e0d0), 0 after `DCM2_ap_node::activate` (0x61dab0). A
    /// passive bond is at the tail of the list, after the active bonds.
    pub passive: bool,
    /// The integer of the node (+48), as for [`Bond::number`]
    pub number: i32,
}

impl Linked for RadiusBond {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}
