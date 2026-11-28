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
//! - The dimension data holds the value at +48, the roots at +100 and +104, the offset at +112, and the two dim ends
//!   at +32 and +40 (notes section 94.5). A dim end holds its geometry at +16, its help object at +24 (null, a help
//!   vector, or a help parameter, told apart by the vtable), its status at +32, and its flag word at +36. Measured with
//!   `gdb` in `x2_comsol_mirror` at the return of the first `DCM_re_evaluate`, and in `b4_comsol`.
//!
//! The comparison matches the nodes of a list by their position. If the scenario ids at one position are different, it
//! gives an order difference, and it compares no more nodes of that list.

use std::collections::BTreeMap;
use std::ffi::c_void;

use dcm_core::model::arena::Id;
use dcm_core::model::dimension::DimensionData;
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
    /// The roots of the chiralities 0 and 1 of the dimension data (+100, +104) of a v node, or `None` for a g node.
    /// `DCM2_dimension_data::set_root` writes them (for example the calls 0x85ca2d and 0x85cab8 of `set_roots`).
    pub data_roots: Option<[i32; 2]>,
    /// The bits of the value V (+48) and of the offset O (+112) of the dimension data of a v node, or `None` for a g
    /// node
    pub data_values: Option<[u64; 2]>,
    /// The help object of each end of the dimension data of a v node: the `DCM2_dim_end` at +32 and +40, and its help
    /// object at +24. `None` for an end with no help object, and for a g node.
    pub help: [Option<HelpState>; 2],
    /// The stars of a pattern node (the geometry types 16, 17, and 25), or `None` for another node
    pub pattern: Option<PatternState>,
}

/// The stars of a pattern node. `DCM2_pattern_diamonds` (0x7e2030) reads the d nodes of the type 42 in the first
/// bonds of the full bond list (+168), as many as the active count (+16), and slot 290 of each star gives the pattern
/// node that `DCM2_g_node_util::directed_distance_pattern` (0x609a50) tests.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PatternState {
    /// `DCM2_g_node_util::directed_distance_pattern(g)` (0x609a50): a linear pattern node that is a system node, with
    /// the active count 2, and with an active radius bond (slot 370, `value_dimensioned`)
    pub directed: bool,
    /// The active count (+16) and the count of all bonds (+20) of the full bond list (+168)
    pub bond_counts: [i32; 2],
    /// The count of the star d nodes (the types 42 and 62, `DCM2_pattern_d_node` and the star d node of a 2D pattern)
    /// in the active bonds (the first bonds of the list, as many as the active count) and in all bonds of the list
    pub stars: [i32; 2],
}

/// The type of the star d node of a pattern star (`DCM2_pattern_d_node`, +236 = 42)
pub const PATTERN_STAR_D: i32 = 42;

/// The type of the star d node of a 2D pattern star (`PATT2D_INT`, +236 = 62)
pub const PATTERN_2D_STAR_D: i32 = 62;

/// Return `true` for the geometry type of a pattern node: 16 (linear), 17 (circular), or 25 (2D).
const fn is_pattern(kind: i32) -> bool {
    matches!(kind, 16 | 17 | 25)
}

/// Return the counts of [`PatternState::stars`] for the types of the d nodes of a bond list, from the head, and the
/// active count `active`. O(n) in the bonds.
fn star_counts(kinds: impl IntoIterator<Item = i32>, active: i32) -> [i32; 2] {
    let mut stars = [0, 0];
    for (position, kind) in (0..).zip(kinds) {
        if matches!(kind, PATTERN_STAR_D | PATTERN_2D_STAR_D) {
            stars[0] += i32::from(position < active);
            stars[1] += 1;
        }
    }
    stars
}

/// The class of a help object: the vtable of the original (the constructor stores the address 0xDE2520 or 0xDE26A0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum HelpKind {
    /// `DCM2_help_vector` (168 bytes, vtable 0xDE2520, constructor 0x61c530)
    Vector,
    /// `DCM2_help_parameter` (0x88 bytes, vtable 0xDE26A0, made in `DCM2_new_help_point` at 0x61c67c)
    Parameter,
    /// A help object of a different class. The port has no such help object.
    Other,
}

/// The state of the help object of one end of the dimension data.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct HelpState {
    /// The class of the help object
    pub kind: HelpKind,
    /// The words of the end and of the help object:
    ///
    /// - 0, 1: the status (+32) and the flag word (+36) of the dim end
    /// - 2, 3, 4: the byte +24 (`undo_for_dynamic`), +28, and +32 of the help object
    /// - 5: the reset state: +160 of a help vector, or +72 of a help parameter
    /// - 6, 7: the parametric end (+76) and the byte +128 (`unmapped`) of a help parameter, or 0
    pub words: [i32; 8],
    /// The bits of the values of the help object, or 0:
    ///
    /// - a help vector: the base vector (+64) and the vector of each transform slot (+80 + 16·k), x before y
    /// - a help parameter: the base parameter (+120) and the parameter of each transform slot (+80 + 8·k)
    pub values: [u64; 12],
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
    /// The identity class: [`NodeState::classes`] 0 (+144)
    IdentityClass,
    /// The parallel class: [`NodeState::classes`] 1 (+148)
    ParallelClass,
    /// The concentric class: [`NodeState::classes`] 2 (+152)
    ConcentricClass,
    /// [`NodeState::data_roots`]
    DataRoots,
    /// The value: [`NodeState::data_values`] 0 (+48)
    DataValue,
    /// The offset: [`NodeState::data_values`] 1 (+112)
    DataOffset,
    /// The class and the words of a help object ([`HelpState::kind`] and [`HelpState::words`]) of [`NodeState::help`]
    HelpPoint,
    /// The values of a help vector ([`HelpState::values`])
    HelpVector,
    /// The values of a help parameter ([`HelpState::values`])
    HelpParameter,
    /// The star d nodes of a pattern node ([`PatternState::stars`])
    PatternStars,
    /// [`PatternState::directed`]
    DirectedPattern,
    /// [`PatternState::bond_counts`]
    PatternBonds,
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
            Self::IdentityClass => "identity_class",
            Self::ParallelClass => "parallel_class",
            Self::ConcentricClass => "concentric_class",
            Self::DataRoots => "data_roots",
            Self::DataValue => "data_value",
            Self::DataOffset => "data_offset",
            Self::HelpPoint => "help_point",
            Self::HelpVector => "help_vector",
            Self::HelpParameter => "help_parameter",
            Self::PatternStars => "pattern_stars",
            Self::DirectedPattern => "directed_pattern",
            Self::PatternBonds => "pattern_bonds",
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
        (
            Field::DataRoots,
            format!("{:?}", a.data_roots),
            format!("{:?}", b.data_roots),
        ),
    ];
    let class = |n: &NodeState, k: usize| format!("{:?}", n.classes.map(|c| c[k]));
    let bits = |n: &NodeState, k: usize| {
        n.data_values
            .map_or_else(|| "none".to_owned(), |v| format!("{:#x}", v[k]))
    };
    let more = [
        (Field::IdentityClass, class(a, 0), class(b, 0)),
        (Field::ParallelClass, class(a, 1), class(b, 1)),
        (Field::ConcentricClass, class(a, 2), class(b, 2)),
        (Field::DataValue, bits(a, 0), bits(b, 0)),
        (Field::DataOffset, bits(a, 1), bits(b, 1)),
    ];
    let pattern =
        |n: &NodeState, f: fn(&PatternState) -> String| n.pattern.as_ref().map_or_else(|| "none".to_owned(), f);
    let patterns = [
        (
            Field::PatternStars,
            pattern(a, |p| format!("{:?}", p.stars)),
            pattern(b, |p| format!("{:?}", p.stars)),
        ),
        (
            Field::DirectedPattern,
            pattern(a, |p| p.directed.to_string()),
            pattern(b, |p| p.directed.to_string()),
        ),
        (
            Field::PatternBonds,
            pattern(a, |p| format!("{:?}", p.bond_counts)),
            pattern(b, |p| format!("{:?}", p.bond_counts)),
        ),
    ];
    for (field, x, y) in fields.into_iter().chain(more).chain(patterns) {
        if x != y {
            add(first, field, location, x, y);
        }
    }
    for (end, (x, y)) in a.help.iter().zip(&b.help).enumerate() {
        compare_help(end, x.as_ref(), y.as_ref(), location, first);
    }
}

/// Compare the help objects of the end `end` of two nodes: the class and the words ([`Field::HelpPoint`]), then the
/// values of the help objects of one class ([`Field::HelpVector`] or [`Field::HelpParameter`]). A value difference gives
/// the index of the first different value. O(1).
fn compare_help(
    end: usize,
    a: Option<&HelpState>,
    b: Option<&HelpState>,
    location: Location,
    first: &mut FirstDifferences,
) {
    let words = |h: Option<&HelpState>| format!("end {end}: {:?}", h.map(|h| (h.kind, h.words)));
    let (x, y) = (words(a), words(b));
    if x != y {
        add(first, Field::HelpPoint, location, x, y);
    }
    let (Some(a), Some(b)) = (a, b) else {
        return;
    };
    let field = match a.kind {
        HelpKind::Vector => Field::HelpVector,
        HelpKind::Parameter => Field::HelpParameter,
        HelpKind::Other => Field::HelpPoint,
    };
    if a.kind != b.kind {
        return;
    }
    if let Some(k) = (0..a.values.len()).find(|&k| a.values[k] != b.values[k]) {
        let value = |h: &HelpState| format!("end {end} [{k}] {:#x}", h.values[k]);
        add(first, field, location, value(a), value(b));
    }
}

/// The mangled name of `DCM2_g_node::creation_number() const` (slot 22, 0x5e5290).
const CREATION_NUMBER: &str = "_ZNK11DCM2_g_node15creation_numberEv";

/// The mangled name of `DCM2_g_node_util::directed_distance_pattern(DCM2_g_node*)` (0x609a50).
const DIRECTED_DISTANCE_PATTERN: &str = "_ZN16DCM2_g_node_util25directed_distance_patternEP11DCM2_g_node";

/// The reader of the state of the original. It calls two functions of the original. The getter of the creation number
/// of a g node reads geometry +36 for a geometry and calls slot 310 (`variable_g`) for a node that is not a geometry. A
/// raw read of +36 is not correct for such a node. The test of a directed distance pattern calls three virtual
/// functions of the pattern node (slots 55, 137, and 370), which only read the node.
#[derive(Clone, Copy, Debug)]
pub struct StateReader {
    /// [`CREATION_NUMBER`]
    creation_number: unsafe extern "C" fn(*const c_void) -> i32,
    /// [`DIRECTED_DISTANCE_PATTERN`]. `DCM2_pattern_diamonds` (0x7e2030) reads the low byte of the result.
    directed_distance_pattern: unsafe extern "C" fn(*const c_void) -> u8,
    /// The loaded addresses of the vtables of a help vector ([`VECTOR_VTABLE`]) and of a help parameter
    /// ([`PARAMETER_VTABLE`])
    help_vtables: [usize; 2],
}

/// The public function that gives the base of the original: `DCM_dimension_system1` is at 0x39a510.
const BASE_SYMBOL: (&str, usize) = ("DCM_dimension_system1", 0x39_a510);
/// The vtable of `DCM2_help_vector`, which its constructor (0x61c532) stores at +0
const VECTOR_VTABLE: usize = 0xDE_2520;
/// The vtable of `DCM2_help_parameter`, which `DCM2_new_help_point` (0x61c67c) stores at +0
const PARAMETER_VTABLE: usize = 0xDE_26A0;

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
        let base = l.address(BASE_SYMBOL.0)? - BASE_SYMBOL.1;
        // SAFETY: the signature comes from the disassembly of the function (one pointer argument, a dword result).
        unsafe {
            Ok(Self {
                creation_number: l.function(CREATION_NUMBER)?,
                directed_distance_pattern: l.function(DIRECTED_DISTANCE_PATTERN)?,
                help_vtables: [base + VECTOR_VTABLE, base + PARAMETER_VTABLE],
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
                                NodeKind::D | NodeKind::R => self.v_state(node, spec.kind, added(node.cast())),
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
            let kind = dword(geometry, 24);
            NodeState {
                id: scenario_id(added, app),
                kind,
                creation_number: (self.creation_number)(g.cast()),
                application: !app.is_null(),
                s_status: s_status(g),
                status: dword(g, 496),
                underdefined: Some(dword(g, 508)),
                data_flags: None,
                roots: None,
                classes: Some([dword(g, 144), dword(g, 148), dword(g, 152)]),
                data_roots: None,
                data_values: None,
                help: [None, None],
                pattern: is_pattern(kind).then(|| self.pattern_state(g)),
            }
        }
    }

    /// Read the stars of a pattern node of the original. O(n) in the bonds.
    ///
    /// The full bond list (+168) holds the active count at +16 and the count of all bonds at +20. Each h node of the
    /// list holds its d node at +56, and the next h node at +16. The d node holds its type at +236.
    ///
    /// # Safety
    ///
    /// `g` must be an active pattern node of the original.
    unsafe fn pattern_state(&self, g: *const u8) -> PatternState {
        // SAFETY: the caller guarantees the node. Its bond list is null or an active list, and each h node of the list
        // holds an active d node.
        unsafe {
            let list = field(g, 168);
            let bond_counts = if list.is_null() {
                [0, 0]
            } else {
                [dword(list, 16), dword(list, 20)]
            };
            let kinds = walk(list).into_iter().map(|h| dword(field(h, 56), 236));
            PatternState {
                directed: (self.directed_distance_pattern)(g.cast()) != 0,
                bond_counts,
                stars: star_counts(kinds, bond_counts[0]),
            }
        }
    }

    /// Read the state of a v node (a d node or an r node) of the original. `kind` is [`NodeKind::D`] or
    /// [`NodeKind::R`], and `added` is `true` for a node that the scenario added.
    ///
    /// # Safety
    ///
    /// `v` must be an active v node of the original, of the kind `kind`.
    ///
    /// # Panics
    ///
    /// If the node has no dimension data (+112). The constructors of the d node (0x405980) and of the r node
    /// (0x9401d0) make it.
    unsafe fn v_state(&self, v: *const u8, kind: NodeKind, added: bool) -> NodeState {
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
                data_roots: Some([dword(data, 100), dword(data, 104)]),
                data_values: Some([qword(data, 48), qword(data, 112)]),
                help: [self.help_state(field(data, 32)), self.help_state(field(data, 40))],
                pattern: None,
            }
        }
    }

    /// Read the help object of a `DCM2_dim_end` of the original (+24), or `None` for a null end or a null help object.
    ///
    /// # Safety
    ///
    /// `end` must be null or an active `DCM2_dim_end` of the original.
    unsafe fn help_state(&self, end: *const u8) -> Option<HelpState> {
        if end.is_null() {
            return None;
        }
        // SAFETY: the caller guarantees the end. A help object of a class of `help_vtables` has the size of its class.
        unsafe {
            let help = field(end, 24);
            if help.is_null() {
                return None;
            }
            let vtable = field(help, 0).addr();
            let kind = match self.help_vtables.iter().position(|&v| v == vtable) {
                Some(0) => HelpKind::Vector,
                Some(_) => HelpKind::Parameter,
                None => HelpKind::Other,
            };
            let byte = |offset: usize| i32::from(help.add(offset).read());
            let mut words = [dword(end, 32), dword(end, 36), 0, 0, 0, 0, 0, 0];
            let mut values = [0; 12];
            match kind {
                HelpKind::Vector => {
                    words[2..6].copy_from_slice(&[byte(24), dword(help, 28), dword(help, 32), dword(help, 160)]);
                    for (k, value) in values.iter_mut().enumerate() {
                        *value = qword(help, 64 + 8 * k);
                    }
                }
                HelpKind::Parameter => {
                    words[2..8].copy_from_slice(&[
                        byte(24),
                        dword(help, 28),
                        dword(help, 32),
                        dword(help, 72),
                        dword(help, 76),
                        byte(128),
                    ]);
                    values[0] = qword(help, 120);
                    for k in 0..5 {
                        values[1 + k] = qword(help, 80 + 8 * k);
                    }
                }
                HelpKind::Other => {}
            }
            Some(HelpState { kind, words, values })
        }
    }
}

/// Read the bits of the qword at `base + offset`.
///
/// # Safety
///
/// `base + offset` must be a readable qword.
unsafe fn qword(base: *const u8, offset: usize) -> u64 {
    // SAFETY: the caller guarantees the field.
    unsafe { base.add(offset).cast::<u64>().read_unaligned() }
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

/// Return the help object of the end `end` of the dimension data of the port, with the fields of [`HelpState`]. A help
/// point with no help vector and no help parameter gives [`HelpKind::Other`]. O(1).
fn port_help(data: &DimensionData, end: usize) -> Option<HelpState> {
    let flag = |b: bool| i32::from(b);
    let mut values = [0; 12];
    if let Some(v) = &data.vectors[end] {
        let h = &v.help;
        for (k, point) in std::iter::once(h.base).chain(h.slots).enumerate() {
            values[2 * k] = point.x.to_bits();
            values[2 * k + 1] = point.y.to_bits();
        }
        let words = [
            v.status,
            i32::from_ne_bytes(v.mask.to_ne_bytes()),
            flag(v.undo_for_dynamic),
            v.dword_28,
            v.dword_32,
            v.reset_state,
            0,
            0,
        ];
        return Some(HelpState {
            kind: HelpKind::Vector,
            words,
            values,
        });
    }
    if let Some(p) = &data.parameters[end] {
        let h = &p.help;
        for (k, t) in std::iter::once(h.base).chain(h.slots).enumerate() {
            values[k] = t.to_bits();
        }
        let words = [
            p.status,
            i32::from_ne_bytes(p.mask.to_ne_bytes()),
            flag(h.undo_for_dynamic),
            h.dword_28,
            h.dword_32,
            h.reset_state,
            h.parametric_end,
            flag(h.unmapped),
        ];
        return Some(HelpState {
            kind: HelpKind::Parameter,
            words,
            values,
        });
    }
    data.help_points[end].then_some(HelpState {
        kind: HelpKind::Other,
        words: [0; 8],
        values,
    })
}

/// The fields [`NodeState::data_roots`], [`NodeState::data_values`], and [`NodeState::help`] of a v node.
type DataFields = (Option<[i32; 2]>, Option<[u64; 2]>, [Option<HelpState>; 2]);

/// Return the roots, the values, and the help objects of the dimension data of a v node of the port. O(1).
fn port_data(data: &DimensionData) -> DataFields {
    (
        Some(data.roots),
        Some([data.value.to_bits(), data.offset.to_bits()]),
        [port_help(data, 0), port_help(data, 1)],
    )
}

/// Return the scenario id of an application pointer of the port, or [`NO_ID`].
fn port_id(app: dcm_types::AppPtr) -> u32 {
    app_id(std::ptr::without_provenance(app.addr())).unwrap_or(NO_ID)
}

/// Return the stars of a pattern node of the port, with the fields of [`PatternState`]. O(n) in the bonds.
fn port_pattern_state(system: &System<PortApp>, g: Id<GNode>) -> PatternState {
    let bond_counts = system.g_nodes[g].bond_counts.0;
    let kinds = nodes_of(&system.bonds, &system.bond_lists, system.g_nodes[g].bonds)
        .into_iter()
        .map(|h| system.d_nodes[system.bonds[h].d_node].kind.0);
    PatternState {
        directed: system.directed_distance_pattern(g),
        bond_counts,
        stars: star_counts(kinds, bond_counts[0]),
    }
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
        data_roots: None,
        data_values: None,
        help: [None, None],
        pattern: is_pattern(geometry.kind.0).then(|| port_pattern_state(system, g)),
    }
}

/// Return the state of a d node of the port.
fn port_d_state(system: &System<PortApp>, d: Id<DNode>) -> NodeState {
    let node = &system.d_nodes[d];
    let (data_roots, data_values, help) = port_data(&node.data);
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
        data_roots,
        data_values,
        help,
        pattern: None,
    }
}

/// Return the state of an r node of the port.
fn port_r_state(system: &System<PortApp>, r: Id<RNode>) -> NodeState {
    let node = &system.r_nodes[r];
    let (data_roots, data_values, help) = port_data(&node.data);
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
        data_roots,
        data_values,
        help,
        pattern: None,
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
            data_roots: Some([0, 0]),
            data_values: Some([0; 2]),
            help: [None, None],
            pattern: None,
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
    fn a_help_object_gives_its_words_and_the_first_different_value() {
        let help = |kind: HelpKind, mask: i32, value: u64| HelpState {
            kind,
            words: [2, mask, 0, 0, 0, 2, 0, 0],
            values: [0, 0, value, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        };
        let mut original = node(9, 1);
        original.help = [
            Some(help(HelpKind::Parameter, 3, 7)),
            Some(help(HelpKind::Vector, 1, 5)),
        ];
        let mut port = original;
        port.help = [
            Some(help(HelpKind::Parameter, 1, 8)),
            Some(help(HelpKind::Vector, 1, 6)),
        ];
        let mut first = FirstDifferences::new();
        compare(4, &system(vec![original]), &system(vec![port]), &mut first);
        let text = |field: Field| (first[&field].original.clone(), first[&field].port.clone());
        assert_eq!(
            text(Field::HelpPoint),
            (
                "end 0: Some((Parameter, [2, 3, 0, 0, 0, 2, 0, 0]))".to_owned(),
                "end 0: Some((Parameter, [2, 1, 0, 0, 0, 2, 0, 0]))".to_owned()
            )
        );
        assert_eq!(
            text(Field::HelpParameter),
            ("end 0 [2] 0x7".to_owned(), "end 0 [2] 0x8".to_owned())
        );
        assert_eq!(
            text(Field::HelpVector),
            ("end 1 [2] 0x5".to_owned(), "end 1 [2] 0x6".to_owned())
        );
        port.help = [None, original.help[1]];
        port.data_values = Some([1, 0]);
        let mut first = FirstDifferences::new();
        compare(4, &system(vec![original]), &system(vec![port]), &mut first);
        assert_eq!(first[&Field::HelpPoint].port, "end 0: None");
        assert_eq!(first[&Field::DataValue].port, "0x1");
        assert!(!first.contains_key(&Field::HelpParameter) && !first.contains_key(&Field::DataOffset));
    }

    #[test]
    fn the_star_counts_read_the_active_bonds_from_the_head() {
        assert_eq!(star_counts([42, 4, 42, 62, 42], 3), [2, 4]);
        assert_eq!(star_counts([4, 16], 2), [0, 0]);
        assert_eq!(star_counts([42, 42], 0), [0, 2]);
        assert!(is_pattern(16) && is_pattern(17) && is_pattern(25) && !is_pattern(15));
    }

    #[test]
    fn a_pattern_node_gives_its_stars_and_the_directed_distance_test() {
        let pattern = PatternState {
            directed: false,
            bond_counts: [1, 8],
            stars: [1, 8],
        };
        let mut original = node(5, 72);
        original.pattern = Some(PatternState {
            directed: true,
            bond_counts: [2, 2],
            stars: [1, 1],
        });
        let mut port = original;
        port.pattern = Some(pattern);
        let mut first = FirstDifferences::new();
        compare(1219, &system(vec![original]), &system(vec![port]), &mut first);
        let text = |field: Field| (first[&field].original.clone(), first[&field].port.clone());
        assert_eq!(text(Field::PatternStars), ("[1, 1]".to_owned(), "[1, 8]".to_owned()));
        assert_eq!(text(Field::DirectedPattern), ("true".to_owned(), "false".to_owned()));
        assert_eq!(text(Field::PatternBonds), ("[2, 2]".to_owned(), "[1, 8]".to_owned()));
        port.pattern = None;
        let mut first = FirstDifferences::new();
        compare(0, &system(vec![original]), &system(vec![port]), &mut first);
        assert_eq!(first[&Field::PatternStars].port, "none");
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
            Field::IdentityClass,
            Field::ParallelClass,
            Field::ConcentricClass,
            Field::DataRoots,
            Field::DataValue,
            Field::DataOffset,
            Field::HelpPoint,
            Field::HelpVector,
            Field::HelpParameter,
            Field::PatternStars,
            Field::DirectedPattern,
            Field::PatternBonds,
        ];
        let mut names: Vec<&str> = fields.iter().map(|f| f.name()).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), fields.len());
    }
}
