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
    /// The five transform slots (+56 to +280) and the rigid concatenation (+336)
    pub slots: TransformSlots,
    /// The cached value that the last cache refresh read from the application (point +392, line base point
    /// and direction +440, circle centre +424 and radius +440)
    pub cached: GeometryValue,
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
    /// The freedoms (+136): `DCM2_gm_degrees_of_freedom` in `initialise`
    pub freedoms: i32,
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
    /// The plan sequence number (+320). −1 means none.
    pub sequence: i32,
    /// The current public status (+496), a `g_node_status`
    pub status: i32,
    /// The under-defined bit set (+508)
    pub underdefined: i32,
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
}

impl Linked for Bond {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}
