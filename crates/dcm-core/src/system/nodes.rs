//! The nodes of a system: the geometry node, the dimension node, and the bond between them (notes sections
//! 23, 93.5, and 103).
//!
//! The original keeps each geometry in its own object, and the g node points to it (+208). The port keeps the
//! geometry inside its node, because no geometry of the slice lives without its node. Each field gives its
//! offset in the original.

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
#[derive(Clone, Debug)]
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
    /// The five transform slots (+56 to +280) and the rigid concatenation (+336)
    pub slots: TransformSlots,
    /// The cached value that the last cache refresh read from the application (point +392, line base point
    /// +424 and direction +440, circle centre +424 and radius +440). `None` for a geometry with no cache
    /// (`DCM2_geometry_base`, or a plain `DCM2_geometry` when option 10000 is off).
    pub cached: Option<GeometryValue>,
}

impl Geometry {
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
            _ => None,
        };
        Self {
            kind,
            type_bit: kind.type_bit(),
            creation_number: 0,
            app,
            internal: false,
            slots: TransformSlots::default(),
            cached,
        }
    }

    /// Return `true` if the type bit has a bit of 0xA703800 (not a geometry).
    #[must_use]
    pub const fn is_not_geometry(&self) -> bool {
        self.type_bit & 0x0A70_3800 != 0
    }
}

/// The two counters of a bond list (+16 and +20). The h node constructor adds 1 to each (the qword at
/// 0xb90200).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct BondCounts(pub [i32; 2]);

/// A geometry node: `DCM2_g_node` (0x210 bytes, constructor 0x5e4ee0, `initialise` 0x5fa9b0).
#[derive(Debug)]
pub struct GNode {
    /// The list fields (+8, +16, +24)
    pub links: Links<GNode>,
    /// The geometry (+208)
    pub geometry: Geometry,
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
    /// The resolvable type of the set bonds (+292): `DCM2_g_node_data::resolvable` (0x90a110) writes 5
    pub set_bond_type: i32,
    /// The case of the s index data (the 16-byte block at +256, its +8). `DCM2_g_node::construct` (0x5e38d0)
    /// writes 2.
    pub s_index_case: SIndexCase,
    /// The root of the node: the first item of the roots vector of the `DCM2_roots` object at +128.
    /// `DCM2_roots::calculate` (0x948440) writes it. `None` until the port computes the root (refer to
    /// `System::calculate_roots`).
    pub root: Option<i32>,
}

impl GNode {
    /// Make an application node: the full constructor 0x5e4ee0 with the arguments of `add_g`. The caller puts
    /// the node at the head of its list and writes the creation number.
    #[must_use]
    pub fn new(geometry: Geometry, bonds: Id<NodeList<Bond>>) -> Self {
        Self {
            links: Links::default(),
            freedoms: geometry.kind.freedoms(),
            geometry,
            fixed: FixedState::FREE,
            bonds,
            bond_counts: BondCounts::default(),
            t_status: [TStatus::Exact; 6],
            heap_key: 0.0,
            depth: -1,
            sequence: 0,
            s_status: [16; 3],
            status: 0,
            previous_status: [0, 0],
            underdefined: -1,
            previous_underdefined: [-1, -1],
            app_d_nodes: Vec::new(),
            bias: None,
            active_bias: None,
            flags: 0,
            flags_492: 0,
            resolvable_type: 0,
            array_index: -1,
            s_index: 0.0,
            set_bond_type: 0,
            s_index_case: SIndexCase::ZERO,
            root: None,
        }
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
}

impl Linked for Bond {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}
