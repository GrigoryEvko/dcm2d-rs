//! Read the state of the nodes of each partition, on the original and on the port, and find the first difference of
//! each field kind (task X.6).
//!
//! A callback log does not show each internal difference. For example, an `abort_dcm` entry has no float, and an
//! internal d node has no application pointer, thus it gives no status callback. [`StateReader::read`] and
//! [`port_state`] read the fields of each node after a public step, and [`compare`] finds the differences.
//!
//! The memory of the original (notes sections 21, 93.5, 111.4, and 118.4). A `gdb` probe of `x2_comsol_model3` at the
//! return of the first `DCM_re_evaluate` measured each offset:
//!
//! - The manager (system +0) holds the creation counter of the g nodes at +36 and of the v nodes at +40.
//! - A partition holds the g lists +56 to +96, the d lists +104 to +144, and the r lists +152 to +168 ([`LISTS`]).
//! - A g node holds the s statuses at +72, +76, and +80, the public status at +496, the under-defined bit set at +508,
//!   and the geometry at +208. The geometry holds its type at +24. Slot 20 of the geometry gives its
//!   `DCM2_geometry_freedom`, or null for a `DCM2_geometry_base`. The freedom holds the application pointer at +40
//!   (`app_frustum_pointer`, 0x2741f0). `DCM2_g_node::creation_number` (slot 22, 0x5e5290) gives the creation number.
//! - A v node (a d node or an r node) holds the s statuses at +72, +76, and +80, the creation number at +148, the
//!   public status at +216, the constraint type at +236, and the dimension data at +112
//!   (`DCM2_v_node::dimension_data`, 0xb85480). The dimension data holds the application pointer at +24 and the flag
//!   word at +120.
//! - A g node holds the identity class at +144, the parallel class at +148, and the concentric class at +152 (the stores
//!   0x35f198 and 0x35f1b6 of the constructor of `DCM2_angular_g_node`, measured with `gdb` in `x2_comsol_mirror`).
//! - A d node holds the circle roots at +240 and +244 (the stores 0x405b98 and 0x405b6a of `set_circle_root`, measured
//!   with `gdb` in `x2_comsol_mirror` for the d node with the creation number 203).
//!
//! The comparison matches the nodes of a list by their position. If the scenario ids at one position are different, it
//! gives an order difference, and it compares no more nodes of that list.

use std::collections::BTreeMap;
use std::ffi::c_void;

use dcm_core::model::arena::Id;
use dcm_core::model::list::{NodeList, nodes_of};
use dcm_core::system::nodes::{DNode, GNode, RNode};
use dcm_core::system::{Partition, System};

use crate::internal::Locator;
use crate::lists::{NO_ID, field, original_partitions, port_g_id, walk};
use crate::loader::{Error, Oracle};
use crate::model::app_id;
use crate::port::PortApp;

/// The kind of the nodes of a list.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NodeKind {
    /// G nodes (`DCM2_g_node`)
    G,
    /// D nodes (`DCM2_d_node`)
    D,
    /// R nodes (`DCM2_r_node`)
    R,
}

/// A list of a partition: its name, its byte offset in a partition of the original, and the kind of its nodes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ListSpec {
    /// The name of the list in a difference
    pub name: &'static str,
    /// The byte offset of the list pointer in a `DCM2_idimension_system` (notes section 21)
    pub offset: usize,
    /// The kind of the nodes
    pub kind: NodeKind,
}

/// Make a [`ListSpec`].
const fn list(name: &'static str, offset: usize, kind: NodeKind) -> ListSpec {
    ListSpec { name, offset, kind }
}

/// The compared lists of a partition, in the order of the comparison. The port has no dormant list, thus it gives an
/// empty list for +96, +112, and +168.
pub const LISTS: [ListSpec; 14] = [
    list("unknown", 56, NodeKind::G),
    list("level_1", 64, NodeKind::G),
    list("resolved", 72, NodeKind::G),
    list("unresolved", 80, NodeKind::G),
    list("unresolvable", 88, NodeKind::G),
    list("dormant", 96, NodeKind::G),
    list("dimensions", 104, NodeKind::D),
    list("dormant_dimensions", 112, NodeKind::D),
    list("pre_res_dimensions", 120, NodeKind::D),
    list("pre_res_system_dimensions", 128, NodeKind::D),
    list("system_dimensions", 144, NodeKind::D),
    list("system_radii", 152, NodeKind::R),
    list("radii", 160, NodeKind::R),
    list("dormant_radii", 168, NodeKind::R),
];

/// The state of one node. The comparison uses all fields except `id`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct NodeState {
    /// The scenario id, or [`NO_ID`] for an internal node
    pub id: u32,
    /// The geometry type (geometry +24) of a g node, or the constraint type (+236) of a v node
    pub kind: i32,
    /// The creation number: slot 22 of a g node (0x5e5290), or +148 of a v node
    pub creation_number: i32,
    /// `true` if the node has an application pointer: geometry +40 of a g node, or dimension data +24 of a v node
    pub application: bool,
    /// The s status of each transform slot (+72, +76, +80): `DCM2_s_node::status` (0x9d6f90) reads one of them
    pub s_status: [i32; 3],
    /// The status of the status pass: +496 (`g_node_status`) of a g node, or +216 (`d_node_status`) of a v node
    pub status: i32,
    /// The under-defined bit set (+508) of a g node, or `None` for a v node
    pub underdefined: Option<i32>,
    /// The flag word of the dimension data (+120) of a v node, or `None` for a g node
    pub data_flags: Option<u32>,
    /// The circle roots of the chiralities 0 and 1 (+240, +244) of a d node, or `None` for a g node and an r node (the
    /// +240 of an r node is its g node). `DCM2_d_node::set_circle_root` (0x407160 and 0x405b40) writes them.
    pub roots: Option<[i32; 2]>,
    /// The identity class (+144), the parallel class (+148), and the concentric class (+152) of a g node, or `None` for
    /// a v node. `prune_identity` (0x632cd0) writes +144, and `DCM2_g_node::equivalent` (0x48cd40) reads +148 and +152.
    pub classes: Option<[i32; 3]>,
}

/// The nodes of each list of [`LISTS`] of one partition, from the head.
pub type PartitionState = [Vec<NodeState>; LISTS.len()];

/// The state of a system after one step.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct SystemState {
    /// The creation counters of the manager: the g nodes (+36) and the v nodes (+40)
    pub counters: [i32; 2],
    /// The partitions, in the order of the partition list of the manager (+24) from the head
    pub partitions: Vec<PartitionState>,
}

/// The kind of a compared field. The comparison gives the first difference of each kind. Add new kinds at the end.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub enum Field {
    /// The number of partitions
    Partitions,
    /// The creation counter of the g nodes (manager +36)
    GeometryCounter,
    /// The creation counter of the v nodes (manager +40)
    NodeCounter,
    /// The scenario id of the node at a position of a list, or "none" after the end of the list
    Order,
    /// [`NodeState::kind`]
    Type,
    /// [`NodeState::creation_number`]
    CreationNumber,
    /// [`NodeState::application`]
    Application,
    /// [`NodeState::s_status`]
    SStatus,
    /// [`NodeState::status`]
    Status,
    /// [`NodeState::underdefined`]
    Underdefined,
    /// [`NodeState::data_flags`]
    DataFlags,
    /// [`NodeState::roots`]
    Roots,
    /// [`NodeState::classes`]
    Classes,
}

impl Field {
    /// Return the name of the kind, as the list of the known state differences writes it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Partitions => "partitions",
            Self::GeometryCounter => "geometry_counter",
            Self::NodeCounter => "node_counter",
            Self::Order => "order",
            Self::Type => "type",
            Self::CreationNumber => "creation_number",
            Self::Application => "application",
            Self::SStatus => "s_status",
            Self::Status => "status",
            Self::Underdefined => "underdefined",
            Self::DataFlags => "data_flags",
            Self::Roots => "roots",
            Self::Classes => "classes",
        }
    }
}

/// The position of a difference. A difference of the system (a counter or the number of partitions) has the
/// partition 0, the list "", the position 0, and the node [`NO_ID`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Location {
    /// The index of the step in the scenario
    pub step: usize,
    /// The index of the partition in the partition list
    pub partition: usize,
    /// The name of the list ([`ListSpec::name`])
    pub list: &'static str,
    /// The position of the node in the list, from the head
    pub position: usize,
    /// The scenario id of the node of the original at the position, or of the port if the original has no node there
    pub node: u32,
}

/// One difference between the states of the two libraries.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct StateDifference {
    /// The kind of the field
    pub field: Field,
    /// Where the difference is
    pub location: Location,
    /// The value of the original
    pub original: String,
    /// The value of the port
    pub port: String,
}

impl std::fmt::Display for StateDifference {
    /// The form of a row of `crate::known_state`: the field, the step, and for a node the partition, the list, the
    /// position, and the scenario id. Then the two values.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let l = &self.location;
        write!(f, "{} after step {}", self.field.name(), l.step)?;
        if !l.list.is_empty() {
            write!(
                f,
                ", partition {}, list {}, position {}, node {}",
                l.partition, l.list, l.position, l.node
            )?;
        }
        write!(f, ": original {}, port {}", self.original, self.port)
    }
}

/// The first difference of each field kind.
pub type FirstDifferences = BTreeMap<Field, StateDifference>;

/// Add a difference to `first` if `first` has no difference of its kind.
fn add(first: &mut FirstDifferences, field: Field, location: Location, original: String, port: String) {
    first.entry(field).or_insert(StateDifference {
        field,
        location,
        original,
        port,
    });
}

/// Compare the states after the step `step`, and add to `first` the first difference of each field kind that `first`
/// does not have. Call it for each step in sequence, thus `first` keeps the first difference of each kind. O(n) in
/// the nodes.
pub fn compare(step: usize, original: &SystemState, port: &SystemState, first: &mut FirstDifferences) {
    let system = Location {
        step,
        partition: 0,
        list: "",
        position: 0,
        node: NO_ID,
    };
    for (k, field) in [Field::GeometryCounter, Field::NodeCounter].into_iter().enumerate() {
        if original.counters[k] != port.counters[k] {
            add(
                first,
                field,
                system,
                original.counters[k].to_string(),
                port.counters[k].to_string(),
            );
        }
    }
    if original.partitions.len() != port.partitions.len() {
        add(
            first,
            Field::Partitions,
            system,
            original.partitions.len().to_string(),
            port.partitions.len().to_string(),
        );
    }
    for (partition, (a, b)) in original.partitions.iter().zip(&port.partitions).enumerate() {
        for (spec, (x, y)) in LISTS.iter().zip(a.iter().zip(b)) {
            let at = |position: usize, node: u32| Location {
                step,
                partition,
                list: spec.name,
                position,
                node,
            };
            compare_list(x, y, at, first);
        }
    }
}

/// Compare two lists by position. Stop at the first position with a different scenario id or with one node only.
/// O(n) in the nodes.
fn compare_list(
    original: &[NodeState],
    port: &[NodeState],
    at: impl Fn(usize, u32) -> Location,
    first: &mut FirstDifferences,
) {
    let id = |node: Option<&NodeState>| node.map_or_else(|| "none".to_owned(), |n| n.id.to_string());
    for position in 0..original.len().max(port.len()) {
        let (a, b) = (original.get(position), port.get(position));
        let node = a.or(b).map_or(NO_ID, |n| n.id);
        match (a, b) {
            (Some(a), Some(b)) if a.id == b.id => compare_nodes(a, b, at(position, node), first),
            _ => {
                add(first, Field::Order, at(position, node), id(a), id(b));
                return;
            }
        }
    }
}

/// Compare the fields of two nodes with the same scenario id.
fn compare_nodes(a: &NodeState, b: &NodeState, location: Location, first: &mut FirstDifferences) {
    let flags = |f: Option<u32>| f.map_or_else(|| "none".to_owned(), |f| format!("{f:#x}"));
    let fields = [
        (Field::Type, a.kind.to_string(), b.kind.to_string()),
        (
            Field::CreationNumber,
            a.creation_number.to_string(),
            b.creation_number.to_string(),
        ),
        (Field::Application, a.application.to_string(), b.application.to_string()),
        (Field::SStatus, format!("{:?}", a.s_status), format!("{:?}", b.s_status)),
        (Field::Status, a.status.to_string(), b.status.to_string()),
        (
            Field::Underdefined,
            format!("{:?}", a.underdefined),
            format!("{:?}", b.underdefined),
        ),
        (Field::DataFlags, flags(a.data_flags), flags(b.data_flags)),
        (Field::Roots, format!("{:?}", a.roots), format!("{:?}", b.roots)),
        (Field::Classes, format!("{:?}", a.classes), format!("{:?}", b.classes)),
    ];
    for (field, x, y) in fields {
        if x != y {
            add(first, field, location, x, y);
        }
    }
}

/// The mangled name of `DCM2_g_node::creation_number() const` (slot 22, 0x5e5290).
const CREATION_NUMBER: &str = "_ZNK11DCM2_g_node15creation_numberEv";

/// The reader of the state of the original. It calls one function of the original: the getter of the creation number
/// of a g node, which reads geometry +36 for a geometry and calls slot 310 (`variable_g`) for a node that is not a
/// geometry. A raw read of +36 is not correct for such a node.
#[derive(Clone, Copy, Debug)]
pub struct StateReader {
    /// [`CREATION_NUMBER`]
    creation_number: unsafe extern "C" fn(*const c_void) -> i32,
}

/// Read the dword at `base + offset`.
///
/// # Safety
///
/// `base + offset` must be a readable dword.
unsafe fn dword(base: *const u8, offset: usize) -> i32 {
    // SAFETY: the caller guarantees the field.
    unsafe { base.add(offset).cast::<i32>().read_unaligned() }
}

/// Read the three s statuses (+72, +76, +80) of an s node.
///
/// # Safety
///
/// `node` must be an active `DCM2_s_node` of the original.
unsafe fn s_status(node: *const u8) -> [i32; 3] {
    // SAFETY: the caller guarantees the node.
    unsafe { [dword(node, 72), dword(node, 76), dword(node, 80)] }
}

impl StateReader {
    /// Find the getter in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If the `.symtab` cannot be read, or if the symbol is missing.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY: the signature comes from the disassembly of the function (one pointer argument, a dword result).
        unsafe {
            Ok(Self {
                creation_number: l.function(CREATION_NUMBER)?,
            })
        }
    }

    /// Read the state of a system of the original. `added` gives `true` for the pointer of a node that the scenario
    /// added, and `false` for an internal node. O(n) in the nodes.
    ///
    /// # Safety
    ///
    /// `ds` must be an active system of the original, after a public call returns and before the next one starts.
    #[must_use]
    pub unsafe fn read(&self, ds: *mut c_void, added: impl Fn(*const c_void) -> bool) -> SystemState {
        // SAFETY: the caller guarantees the system. The manager is at +0, and each partition is active. Each node of
        // a list is an active node of the kind of the list.
        unsafe {
            let manager = field(ds.cast(), 0);
            let partitions = original_partitions(ds)
                .into_iter()
                .map(|p| {
                    LISTS.map(|spec| {
                        walk(field(p.cast(), spec.offset))
                            .into_iter()
                            .map(|node| match spec.kind {
                                NodeKind::G => self.g_state(node, added(node.cast())),
                                NodeKind::D | NodeKind::R => v_state(node, spec.kind, added(node.cast())),
                            })
                            .collect()
                    })
                })
                .collect();
            SystemState {
                counters: [dword(manager, 36), dword(manager, 40)],
                partitions,
            }
        }
    }

    /// Read the state of a g node of the original. `added` is `true` for a node that the scenario added.
    ///
    /// # Safety
    ///
    /// `g` must be an active g node of the original.
    unsafe fn g_state(&self, g: *const u8, added: bool) -> NodeState {
        // SAFETY: the caller guarantees the node. Its geometry (+208) is not null: the getter of the creation number
        // reads it with no test.
        unsafe {
            let geometry = field(g, 208);
            let freedom = geometry_freedom(geometry);
            let app = if freedom.is_null() {
                std::ptr::null()
            } else {
                field(freedom, 40)
            };
            NodeState {
                id: scenario_id(added, app),
                kind: dword(geometry, 24),
                creation_number: (self.creation_number)(g.cast()),
                application: !app.is_null(),
                s_status: s_status(g),
                status: dword(g, 496),
                underdefined: Some(dword(g, 508)),
                data_flags: None,
                roots: None,
                classes: Some([dword(g, 144), dword(g, 148), dword(g, 152)]),
            }
        }
    }
}

/// The vtable slot of `geometry_freedom()` of a geometry (slot 20). `DCM2_geometry_freedom::geometry_freedom`
/// (0x2741a0) gives the geometry. The function of a `DCM2_geometry_base` (0x5d1950) gives null: that class has 0x20
/// bytes only, thus it has no +40 (the notes of `make_geometry_data`, 0x5e4750). Measured in `b4_comsol` for the two
/// star nodes.
const SLOT_GEOMETRY_FREEDOM: usize = 20;

/// Return the `DCM2_geometry_freedom` of a geometry of the original (slot 20), or null.
///
/// # Safety
///
/// `geometry` must be an active geometry of the original.
unsafe fn geometry_freedom(geometry: *const u8) -> *const u8 {
    // SAFETY: the caller guarantees the geometry. The vtable has the slot 20, a const function with no argument.
    unsafe {
        let vtable = field(geometry, 0).cast::<unsafe extern "C" fn(*const u8) -> *const u8>();
        (vtable.add(SLOT_GEOMETRY_FREEDOM).read())(geometry)
    }
}

/// Return the scenario id of a node of the original: the id of its application pointer `app` for a node that the
/// scenario added, else [`NO_ID`]. The port gives the id of the application pointer (`port_g_id`), thus after
/// `DCM_change_pointer` the two libraries give the id of the new pointer.
fn scenario_id(added: bool, app: *const u8) -> u32 {
    if added {
        app_id(app.cast()).unwrap_or(NO_ID)
    } else {
        NO_ID
    }
}

/// Read the state of a v node (a d node or an r node) of the original. `kind` is [`NodeKind::D`] or [`NodeKind::R`],
/// and `added` is `true` for a node that the scenario added.
///
/// # Safety
///
/// `v` must be an active v node of the original, of the kind `kind`.
///
/// # Panics
///
/// If the node has no dimension data (+112). The constructors of the d node (0x405980) and of the r node (0x9401d0)
/// make it.
unsafe fn v_state(v: *const u8, kind: NodeKind, added: bool) -> NodeState {
    // SAFETY: the caller guarantees the node.
    unsafe {
        let data = field(v, 112);
        assert!(
            !data.is_null(),
            "the v node {v:p} of the original has no dimension data (+112, 0xb85480)"
        );
        NodeState {
            id: scenario_id(added, field(data, 24)),
            kind: dword(v, 236),
            creation_number: dword(v, 148),
            application: !field(data, 24).is_null(),
            s_status: s_status(v),
            status: dword(v, 216),
            underdefined: None,
            data_flags: Some(data.add(120).cast::<u32>().read_unaligned()),
            roots: (kind == NodeKind::D).then(|| [dword(v, 240), dword(v, 244)]),
            classes: None,
        }
    }
}

/// Return the scenario id of an application pointer of the port, or [`NO_ID`].
fn port_id(app: dcm_types::AppPtr) -> u32 {
    app_id(std::ptr::without_provenance(app.addr())).unwrap_or(NO_ID)
}

/// Return the state of a g node of the port.
fn port_g_state(system: &System<PortApp>, g: Id<GNode>) -> NodeState {
    let node = &system.g_nodes[g];
    let geometry = system.geometry(g);
    NodeState {
        id: port_g_id(system, g),
        kind: geometry.kind.0,
        creation_number: geometry.creation_number,
        application: !geometry.app.is_null(),
        s_status: node.s_status,
        status: node.status,
        underdefined: Some(node.underdefined),
        data_flags: None,
        roots: None,
        classes: Some([node.identity_class, node.classes[0], node.classes[1]]),
    }
}

/// Return the state of a d node of the port.
fn port_d_state(system: &System<PortApp>, d: Id<DNode>) -> NodeState {
    let node = &system.d_nodes[d];
    NodeState {
        id: port_id(node.app),
        kind: node.kind.0,
        creation_number: node.creation_number,
        application: node.data.has_app,
        s_status: node.s_status,
        status: node.status,
        underdefined: None,
        data_flags: Some(node.data.flags),
        roots: Some(node.circle_roots),
        classes: None,
    }
}

/// Return the state of an r node of the port.
fn port_r_state(system: &System<PortApp>, r: Id<RNode>) -> NodeState {
    let node = &system.r_nodes[r];
    NodeState {
        id: port_id(node.app),
        kind: node.kind.0,
        creation_number: node.creation_number,
        application: node.data.has_app,
        s_status: node.s_status,
        status: node.status,
        underdefined: None,
        data_flags: Some(node.data.flags),
        roots: None,
        classes: None,
    }
}

/// Return the nodes of the list `spec` of the partition `p` of the port, from the head. O(n) in the nodes.
///
/// # Panics
///
/// If `spec` is not a list of [`LISTS`].
fn port_list(system: &System<PortApp>, p: Id<Partition>, spec: &ListSpec) -> Vec<NodeState> {
    let partition = &system.partitions[p];
    let g = |list: Option<Id<NodeList<GNode>>>| {
        list.map_or_else(Vec::new, |l| {
            nodes_of(&system.g_nodes, &system.g_lists, l)
                .into_iter()
                .map(|g| port_g_state(system, g))
                .collect()
        })
    };
    let d = |list: Id<NodeList<DNode>>| {
        nodes_of(&system.d_nodes, &system.d_lists, list)
            .into_iter()
            .map(|d| port_d_state(system, d))
            .collect()
    };
    let r = |list: Option<Id<NodeList<RNode>>>| {
        list.map_or_else(Vec::new, |l| {
            nodes_of(&system.r_nodes, &system.r_lists, l)
                .into_iter()
                .map(|r| port_r_state(system, r))
                .collect()
        })
    };
    match spec.offset {
        56 => g(Some(partition.unknown)),
        64 => g(partition.plan.level_1_list),
        72 => g(Some(partition.resolved)),
        80 => g(Some(partition.unresolved)),
        88 => g(partition.plan.unresolvable),
        104 => d(partition.dimensions),
        120 => d(partition.pre_res_dimensions),
        128 => d(partition.pre_res_system_dimensions),
        144 => d(partition.system_dimensions),
        152 => r(partition.system_radii),
        160 => r(partition.radii),
        // The port has no dormant list (`make_dormant`, slot 136).
        96 | 112 | 168 => Vec::new(),
        offset => panic!(
            "the list +{offset} ({}) of a partition has no reader of the port (task X.6)",
            spec.name
        ),
    }
}

/// Return the state of a system of the port. O(n) in the nodes.
#[must_use]
pub fn port_state(system: &System<PortApp>) -> SystemState {
    SystemState {
        counters: [system.globals.geometry_counter, system.globals.node_counter],
        partitions: system
            .partition_list
            .iter()
            .map(|&p| LISTS.map(|spec| port_list(system, p, &spec)))
            .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Return a node state with the id `id` and the creation number `cn`.
    fn node(id: u32, cn: i32) -> NodeState {
        NodeState {
            id,
            kind: 4,
            creation_number: cn,
            application: id != NO_ID,
            s_status: [11; 3],
            status: 11,
            underdefined: None,
            data_flags: Some(0x2200_0000),
            roots: Some([0, 0]),
            classes: None,
        }
    }

    /// Return a system with one partition and the nodes `system` in the system dimension list.
    fn system(system: Vec<NodeState>) -> SystemState {
        let mut partition = PartitionState::default();
        partition[10] = system;
        SystemState {
            counters: [10, 15],
            partitions: vec![partition],
        }
    }

    #[test]
    fn the_comparison_keeps_the_first_difference_of_each_kind() {
        let original = system(vec![node(NO_ID, 15), node(NO_ID, 13)]);
        let mut port = system(vec![node(NO_ID, 14), node(NO_ID, 13)]);
        port.partitions[0][10][1].s_status = [1; 3];
        port.partitions[0][10][1].data_flags = Some(0x0200_00d0);
        port.counters[1] = 14;
        let mut first = FirstDifferences::new();
        compare(57, &original, &port, &mut first);
        port.partitions[0][10][0].s_status = [1; 3];
        compare(58, &original, &port, &mut first);
        let kinds: Vec<Field> = first.keys().copied().collect();
        assert_eq!(
            kinds,
            [
                Field::NodeCounter,
                Field::CreationNumber,
                Field::SStatus,
                Field::DataFlags
            ]
        );
        let s = &first[&Field::SStatus];
        assert_eq!((s.location.step, s.location.position), (57, 1));
        assert_eq!(s.location.list, "system_dimensions");
        assert_eq!((s.original.as_str(), s.port.as_str()), ("[11, 11, 11]", "[1, 1, 1]"));
        assert_eq!(first[&Field::DataFlags].port, "0x20000d0");
        assert_eq!(
            first[&Field::CreationNumber].to_string(),
            "creation_number after step 57, partition 0, list system_dimensions, position 0, node 0: original 15, \
             port 14"
        );
        assert_eq!(
            first[&Field::NodeCounter].to_string(),
            "node_counter after step 57: original 15, port 14"
        );
    }

    #[test]
    fn an_order_difference_stops_the_comparison_of_its_list() {
        let original = system(vec![node(7, 1), node(8, 2), node(9, 3)]);
        let mut port = system(vec![node(7, 1), node(9, 30)]);
        port.partitions.push(PartitionState::default());
        let mut first = FirstDifferences::new();
        compare(3, &original, &port, &mut first);
        let kinds: Vec<Field> = first.keys().copied().collect();
        assert_eq!(kinds, [Field::Partitions, Field::Order]);
        let order = &first[&Field::Order];
        assert_eq!((order.location.position, order.location.node), (1, 8));
        assert_eq!((order.original.as_str(), order.port.as_str()), ("8", "9"));
        assert_eq!(first[&Field::Partitions].port, "2");
    }

    #[test]
    fn a_missing_node_is_an_order_difference() {
        let original = system(vec![node(NO_ID, 15)]);
        let port = system(Vec::new());
        let mut first = FirstDifferences::new();
        compare(0, &original, &port, &mut first);
        let order = &first[&Field::Order];
        assert_eq!((order.original.as_str(), order.port.as_str()), ("0", "none"));
        assert!(compare_is_empty(&original));
    }

    /// Return `true` if a state has no difference from itself.
    fn compare_is_empty(state: &SystemState) -> bool {
        let mut first = FirstDifferences::new();
        compare(0, state, state, &mut first);
        first.is_empty()
    }

    #[test]
    #[should_panic(expected = "the list +8 (owner) of a partition has no reader of the port (task X.6)")]
    fn a_list_with_no_reader_of_the_port_is_a_named_panic() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("scenarios")
            .join("two_points.json");
        let scenario = crate::Scenario::read(&path).expect("read the scenario");
        let spec = list("owner", 8, NodeKind::G);
        let _ = crate::port::PortRunner.run_with(&scenario, |system| {
            let p = system.partition_list[0];
            port_list(system, p, &spec)
        });
    }

    #[test]
    fn each_list_has_a_unique_offset_and_name() {
        for (i, a) in LISTS.iter().enumerate() {
            for b in &LISTS[i + 1..] {
                assert!(a.offset < b.offset, "{a:?} {b:?}");
                assert_ne!(a.name, b.name);
            }
        }
        assert_eq!(LISTS[10].name, "system_dimensions");
    }

    #[test]
    fn each_field_has_a_unique_name() {
        let fields = [
            Field::Partitions,
            Field::GeometryCounter,
            Field::NodeCounter,
            Field::Order,
            Field::Type,
            Field::CreationNumber,
            Field::Application,
            Field::SStatus,
            Field::Status,
            Field::Underdefined,
            Field::DataFlags,
            Field::Roots,
            Field::Classes,
        ];
        let mut names: Vec<&str> = fields.iter().map(|f| f.name()).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), fields.len());
    }
}
