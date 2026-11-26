//! Read the node lists of each partition of an activesystem, on the original and on the port, and call the steps of a
//! partition solve of the original one at a time.
//!
//! The memory of the original (notes sections 19, 21, and 99.1):
//!
//! - The public `dimension_system` holds the manager at +0. The manager holds its partition list at +24.
//! - A node list holds its head at +8. A node holds its next node at +16. The lists are circular.
//! - A partition (`DCM2_idimension_system`) is a node of the partition list. It holds a pointer to each of its lists:
//!   `unknown_list` (+56), `resolved_list` (+72), `unresolved_list` (+80), `unresolvable_list` (+88), and
//!   `dimension_list` (+104).
//!
//! The port keeps the unresolvable list in the plan state, and makes it at the first resolve.

use std::ffi::c_void;

use dcm_core::model::arena::Id;
use dcm_core::model::geometry::GeometryValue;
use dcm_core::model::list::{NodeList, nodes_of};
use dcm_core::system::nodes::{DNode, GNode};
use dcm_core::system::{Partition, System};

use crate::internal::Locator;
use crate::loader::{Error, Oracle};
use crate::model::app_id;
use crate::port::PortApp;
use crate::transform::TransformValue;

/// The id that a list gives for a node with no scenario id, for example an internal node of the solver.
pub const NO_ID: u32 = 0;

/// The byte offsets of the lists of a partition of the original, in the order of the fields of [`PartitionLists`].
const LIST_OFFSETS: [usize; 5] = [56, 72, 80, 88, 104];

/// The lists of one partition, as scenario ids from the head to the tail.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct PartitionLists {
    /// `unknown_list` (+56)
    pub unknown: Vec<u32>,
    /// `resolved_list` (+72)
    pub resolved: Vec<u32>,
    /// `unresolved_list` (+80)
    pub unresolved: Vec<u32>,
    /// `unresolvable_list` (+88)
    pub unresolvable: Vec<u32>,
    /// `dimension_list` (+104)
    pub dimensions: Vec<u32>,
    /// The bond list (+168) of each g node of the four g lists, sorted by the id of the g node
    pub bonds: Vec<Bonds>,
}

/// The bond list (+168) of one g node.
#[derive(Clone, PartialEq, Eq, PartialOrd, Ord, Debug, Default)]
pub struct Bonds {
    /// The id of the g node
    pub g: u32,
    /// The active count (+16) and the count of all bonds (+20) of the list
    pub counts: [i32; 2],
    /// The id of the d node (h node +56) of each bond, from the head
    pub d_nodes: Vec<u32>,
}

impl PartitionLists {
    /// Make the lists from the five id lists in the order of [`LIST_OFFSETS`], and the bond list of each g node.
    /// O(n log n).
    fn from_array(
        [unknown, resolved, unresolved, unresolvable, dimensions]: [Vec<u32>; 5],
        mut bonds: Vec<Bonds>,
    ) -> Self {
        bonds.sort_unstable();
        Self {
            unknown,
            resolved,
            unresolved,
            unresolvable,
            dimensions,
            bonds,
        }
    }

    /// Return `true` if all five lists are empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.unknown.is_empty()
            && self.resolved.is_empty()
            && self.unresolved.is_empty()
            && self.unresolvable.is_empty()
            && self.dimensions.is_empty()
    }
}

impl std::fmt::Display for PartitionLists {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "unknown {:?} resolved {:?} unresolved {:?} unresolvable {:?} dimensions {:?} bonds",
            self.unknown, self.resolved, self.unresolved, self.unresolvable, self.dimensions
        )?;
        for b in &self.bonds {
            write!(f, " {}:{:?}{:?}", b.g, b.counts, b.d_nodes)?;
        }
        Ok(())
    }
}

/// Read the pointer at `base + offset`.
///
/// # Safety
///
/// `base + offset` must be a readable, aligned pointer field.
unsafe fn field(base: *const u8, offset: usize) -> *const u8 {
    // SAFETY: the caller guarantees the field.
    unsafe { base.add(offset).cast::<*const u8>().read() }
}

/// Return the nodes of a circular list of the original, from the head. A null list gives no node. O(n).
///
/// # Safety
///
/// `list` must be null or an active`DCM2_node_list` of the original.
unsafe fn walk(list: *const u8) -> Vec<*const u8> {
    let mut nodes = Vec::new();
    if list.is_null() {
        return nodes;
    }
    // SAFETY: the list is active, thus its head and the next field of each node are valid.
    unsafe {
        let head = field(list, 8);
        let mut node = head;
        while !node.is_null() {
            nodes.push(node);
            node = field(node, 16);
            if node == head {
                break;
            }
        }
    }
    nodes
}

/// Return the partitions of a system of the original, in the order of the partition list from the head. O(n).
///
/// # Safety
///
/// `ds` must be an activesystem of the original.
#[must_use]
pub unsafe fn original_partitions(ds: *mut c_void) -> Vec<*mut c_void> {
    // SAFETY: the system holds the manager at +0, and the manager holds the partition list at +24.
    unsafe {
        let manager = field(ds.cast(), 0);
        walk(field(manager, 24))
            .into_iter()
            .map(|p| p.cast_mut().cast())
            .collect()
    }
}

/// Return the lists of one partition of the original. `id_of` gives the scenario id of a node pointer, or `None`
/// for a node with no id ([`NO_ID`]). O(n).
///
/// # Safety
///
/// `partition` must be an activepartition of the original.
#[must_use]
pub unsafe fn original_lists(partition: *mut c_void, id_of: impl Fn(*const c_void) -> Option<u32>) -> PartitionLists {
    let p: *const u8 = partition.cast_const().cast();
    let lists = LIST_OFFSETS.map(|offset| {
        // SAFETY: the partition is active, thus each list pointer is null or an activelist.
        unsafe { walk(field(p, offset)) }
    });
    let bonds = lists[..4]
        .iter()
        .flatten()
        .map(|&g| {
            // SAFETY: a node of a g list is an activeg node. Its bond list (+168) is null or an activelist with the two
            // counters at +16 and +20. Each h node of the list holds its d node at +56.
            let (counts, d_nodes) = unsafe {
                let list = field(g, 168);
                if list.is_null() {
                    ([0, 0], Vec::new())
                } else {
                    let d_nodes = walk(list)
                        .into_iter()
                        .map(|h| id_of(field(h, 56).cast()).unwrap_or(NO_ID))
                        .collect();
                    (
                        [list.add(16).cast::<i32>().read(), list.add(20).cast::<i32>().read()],
                        d_nodes,
                    )
                }
            };
            Bonds {
                g: id_of(g.cast()).unwrap_or(NO_ID),
                counts,
                d_nodes,
            }
        })
        .collect();
    PartitionLists::from_array(
        lists.map(|nodes| {
            nodes
                .into_iter()
                .map(|node| id_of(node.cast()).unwrap_or(NO_ID))
                .collect()
        }),
        bonds,
    )
}

/// Return the lists of each partition of a system of the original, in the order of the partition list. O(n).
///
/// # Safety
///
/// `ds` must be an activesystem of the original.
#[must_use]
pub unsafe fn original_system_lists(
    ds: *mut c_void,
    id_of: impl Fn(*const c_void) -> Option<u32>,
) -> Vec<PartitionLists> {
    // SAFETY: the caller guarantees the system, thus each partition is active.
    unsafe { original_partitions(ds) }
        .into_iter()
        .map(|p| unsafe { original_lists(p, &id_of) })
        .collect()
}

/// Return the scenario id of a g node of the port, or [`NO_ID`].
fn port_g_id(system: &System<PortApp>, g: Id<GNode>) -> u32 {
    let app = system.g_nodes[g].geometry.app;
    app_id(std::ptr::without_provenance(app.addr())).unwrap_or(NO_ID)
}

/// Return the ids of a g node list of the port, from the head. O(n).
fn port_g_list(system: &System<PortApp>, list: Option<Id<NodeList<GNode>>>) -> Vec<u32> {
    list.map_or_else(Vec::new, |l| {
        nodes_of(&system.g_nodes, &system.g_lists, l)
            .into_iter()
            .map(|g| port_g_id(system, g))
            .collect()
    })
}

/// Return the lists of one partition of the port. O(n).
#[must_use]
pub fn port_lists(system: &System<PortApp>, p: Id<Partition>) -> PartitionLists {
    let partition = &system.partitions[p];
    let d_id = |d: Id<DNode>| app_id(std::ptr::without_provenance(system.d_nodes[d].app.addr())).unwrap_or(NO_ID);
    let dimensions = nodes_of(&system.d_nodes, &system.d_lists, partition.dimensions)
        .into_iter()
        .map(d_id)
        .collect();
    let g_lists = [
        Some(partition.unknown),
        Some(partition.resolved),
        Some(partition.unresolved),
        partition.plan.unresolvable,
    ];
    let bonds = g_lists
        .into_iter()
        .flatten()
        .flat_map(|l| nodes_of(&system.g_nodes, &system.g_lists, l))
        .map(|g| Bonds {
            g: port_g_id(system, g),
            counts: system.g_nodes[g].bond_counts.0,
            d_nodes: nodes_of(&system.bonds, &system.bond_lists, system.g_nodes[g].bonds)
                .into_iter()
                .map(|h| d_id(system.bonds[h].d_node))
                .collect(),
        })
        .collect();
    PartitionLists::from_array(
        [
            port_g_list(system, g_lists[0]),
            port_g_list(system, g_lists[1]),
            port_g_list(system, g_lists[2]),
            port_g_list(system, g_lists[3]),
            dimensions,
        ],
        bonds,
    )
}

/// Return the lists of each partition of the port, in the order of the partition list. O(n).
#[must_use]
pub fn port_system_lists(system: &System<PortApp>) -> Vec<PartitionLists> {
    system.partition_list.iter().map(|&p| port_lists(system, p)).collect()
}

/// The byte offset of the geometry in a g node of the original.
const G_GEOMETRY: usize = 208;
/// The byte offset of the first transform slot in a geometry. Slot k is at +56 + 56·k.
const GEOMETRY_SLOTS: usize = 56;
/// The byte offset of the pointer to the rigid concatenation in a geometry. A null pointer means no concatenation.
const GEOMETRY_RIGID: usize = 336;

/// The transform state of the geometry of one g node (notes sections 94.4 and 105.2).
#[derive(Clone, PartialEq, Debug)]
pub struct GeometryState {
    /// The five transform slots (+56 + 56·k)
    pub slots: [TransformValue; 5],
    /// The rigid concatenation (+336), if the geometry has one
    pub rigid: Option<TransformValue>,
    /// The cached values: the position of a point (+392), the base point and the direction of a line (+424, +440),
    /// or the centre and the radius of a circle (+424, +440). Other types give no value.
    pub cached: Vec<f64>,
}

impl std::fmt::Display for GeometryState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let bits = |values: &[f64]| {
            values
                .iter()
                .map(|v| format!("{v:?} [{:016x}]", v.to_bits()))
                .collect::<Vec<_>>()
                .join(", ")
        };
        let transform = |t: &TransformValue| {
            format!(
                "{} scale {:?} offsets ({:?}, {:?})",
                bits(&[t.c, t.s, t.tx, t.ty]),
                t.scale,
                t.offset_1,
                t.offset_2
            )
        };
        writeln!(f, "    cached {}", bits(&self.cached))?;
        for (k, t) in self.slots.iter().enumerate() {
            writeln!(f, "    slot {k}: {}", transform(t))?;
        }
        match &self.rigid {
            Some(t) => write!(f, "    rigid: {}", transform(t)),
            None => write!(f, "    rigid: none"),
        }
    }
}

/// Return the transform state of the geometry of a g node of the original.
///
/// # Safety
///
/// `g` must be an active g node of the original with a geometry.
///
/// # Errors
///
/// If a scale object has an unknown kind.
pub unsafe fn original_geometry_state(g: *const c_void) -> Result<GeometryState, Error> {
    // SAFETY: the caller guarantees an active g node. Its geometry holds five transforms at +56 + 56·k, a pointer
    // to the rigid concatenation or null at +336, and its type at +24.
    unsafe {
        let geometry = field(g.cast(), G_GEOMETRY);
        let mut slots = [TransformValue::IDENTITY; 5];
        for (k, slot) in slots.iter_mut().enumerate() {
            *slot = TransformValue::read(geometry.add(GEOMETRY_SLOTS * (k + 1)).cast())?;
        }
        let rigid = field(geometry, GEOMETRY_RIGID);
        let rigid = if rigid.is_null() {
            None
        } else {
            Some(TransformValue::read(rigid.cast())?)
        };
        let values = |offset: usize, n: usize| -> Vec<f64> {
            (0..n)
                .map(|i| geometry.add(offset + 8 * i).cast::<f64>().read())
                .collect()
        };
        let cached = match geometry.add(24).cast::<i32>().read() {
            0 => values(392, 2),
            1 => values(424, 4),
            2 => values(424, 3),
            _ => Vec::new(),
        };
        Ok(GeometryState { slots, rigid, cached })
    }
}

/// Return the g node of the port that has the scenario id `id`. O(n) in the g nodes.
#[must_use]
pub fn port_g_node(system: &System<PortApp>, id: u32) -> Option<Id<GNode>> {
    system
        .g_nodes
        .iter()
        .map(|(g, _)| g)
        .find(|&g| port_g_id(system, g) == id)
}

/// Return the transform state of the geometry of a g node of the port.
#[must_use]
pub fn port_geometry_state(system: &System<PortApp>, g: Id<GNode>) -> GeometryState {
    let geometry = &system.g_nodes[g].geometry;
    let cached = match geometry.cached {
        Some(GeometryValue::Point { position }) => vec![position.x, position.y],
        Some(GeometryValue::Line { point, direction }) => vec![point.x, point.y, direction.x, direction.y],
        Some(GeometryValue::Circle { centre, radius }) => vec![centre.x, centre.y, radius],
        None => Vec::new(),
    };
    GeometryState {
        slots: geometry.slots.slots.each_ref().map(TransformValue::from_core),
        rigid: geometry.slots.rigid.as_ref().map(TransformValue::from_core),
        cached,
    }
}

/// The mangled names of the steps.
mod names {
    /// `DCM2_idim_sys_manager::partition()`
    pub const PARTITION: &str = "_ZN21DCM2_idim_sys_manager9partitionEv";
    /// `DCM2_idimension_system::reset(bool, bool, bool, bool)`
    pub const RESET: &str = "_ZN22DCM2_idimension_system5resetEbbbb";
    /// `DCM2_idimension_system::order_dcm()`
    pub const ORDER_DCM: &str = "_ZN22DCM2_idimension_system9order_dcmEv";
    /// `DCM2_idimension_system::prepare(DCM2_command_execution, DCM2_last_status*, bool)`
    pub const PREPARE: &str = "_ZN22DCM2_idimension_system7prepareE22DCM2_command_executionP16DCM2_last_statusb";
    /// `DCM2_idimension_system::resolve_geometries(int, DCM2_g_node* const*, int, bool, bool)`
    pub const RESOLVE_GEOMETRIES: &str = "_ZN22DCM2_idimension_system18resolve_geometriesEiPKP11DCM2_g_nodeibb";
    /// `DCM2_idimension_system::prepare_for_resolve(int, DCM2_g_node* const*, bool, bool)`
    pub const PREPARE_FOR_RESOLVE: &str = "_ZN22DCM2_idimension_system19prepare_for_resolveEiPKP11DCM2_g_nodebb";
    /// `DCM2_idimension_system::resolve_more(bool)`
    pub const RESOLVE_MORE: &str = "_ZN22DCM2_idimension_system12resolve_moreEb";
}

/// Typed pointers to the steps of a partition solve of the original. Each step acts on an activepartition and can
/// call the application, thus call them only while a run of the original is active (in a hook of
/// [`crate::Runner::run_with`]).
#[derive(Clone, Copy, Debug)]
pub struct PartitionSteps {
    /// [`names::PARTITION`] on the manager
    partition: unsafe extern "C" fn(*mut c_void) -> u8,
    /// [`names::RESET`]
    reset: unsafe extern "C" fn(*mut c_void, bool, bool, bool, bool) -> u64,
    /// [`names::ORDER_DCM`]
    order_dcm: unsafe extern "C" fn(*mut c_void),
    /// [`names::PREPARE`]: the command, then a pointer to the last status
    prepare: unsafe extern "C" fn(*mut c_void, i32, *mut i32, bool) -> u8,
    /// [`names::RESOLVE_GEOMETRIES`]
    resolve_geometries: unsafe extern "C" fn(*mut c_void, i32, *const *mut c_void, i32, bool, bool) -> u8,
    /// [`names::PREPARE_FOR_RESOLVE`]
    prepare_for_resolve: unsafe extern "C" fn(*mut c_void, i32, *const *mut c_void, bool, bool) -> u8,
    /// [`names::RESOLVE_MORE`]
    resolve_more: unsafe extern "C" fn(*mut c_void, bool) -> u8,
}

impl PartitionSteps {
    /// Find the steps in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If the `.symtab` cannot be read, or if a symbol is missing.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY (each field): the signature comes from the decompiled text of the function.
        unsafe {
            Ok(Self {
                partition: l.function(names::PARTITION)?,
                reset: l.function(names::RESET)?,
                order_dcm: l.function(names::ORDER_DCM)?,
                prepare: l.function(names::PREPARE)?,
                resolve_geometries: l.function(names::RESOLVE_GEOMETRIES)?,
                prepare_for_resolve: l.function(names::PREPARE_FOR_RESOLVE)?,
                resolve_more: l.function(names::RESOLVE_MORE)?,
            })
        }
    }

    /// `DCM2_idim_sys_manager::partition()` (0x6ac5a0) on the manager of `ds`. The result is the result of the
    /// function.
    ///
    /// # Safety
    ///
    /// `ds` must be an activesystem of the original, in an active run.
    pub unsafe fn partition(&self, ds: *mut c_void) -> bool {
        // SAFETY: the system holds the manager at +0. The caller guarantees the run.
        unsafe { (self.partition)(field(ds.cast(), 0).cast_mut().cast()) != 0 }
    }

    /// `DCM2_idimension_system::reset(a1, a2, a3, a4)` (0x641bd0).
    ///
    /// # Safety
    ///
    /// `p` must be an activepartition of the original, in an active run.
    pub unsafe fn reset(&self, p: *mut c_void, a1: bool, a2: bool, a3: bool, a4: bool) {
        // SAFETY: the caller guarantees the partition and the run.
        unsafe { (self.reset)(p, a1, a2, a3, a4) };
    }

    /// `DCM2_idimension_system::order_dcm()` (0x635cc0).
    ///
    /// # Safety
    ///
    /// As [`Self::reset`].
    pub unsafe fn order_dcm(&self, p: *mut c_void) {
        // SAFETY: the caller guarantees the partition and the run.
        unsafe { (self.order_dcm)(p) };
    }

    /// `DCM2_idimension_system::prepare(command, &last, a3)` (0x6413f0). The result is the result of the function.
    ///
    /// # Safety
    ///
    /// As [`Self::reset`].
    pub unsafe fn prepare(&self, p: *mut c_void, command: i32, a3: bool) -> bool {
        let mut last = 0;
        // SAFETY: the caller guarantees the partition and the run. `last` is a 4-byte enum.
        unsafe { (self.prepare)(p, command, &raw mut last, a3) != 0 }
    }

    /// `DCM2_idimension_system::resolve_geometries(0, null, 0, false, false)` (0x64f210), as `evaluate` and
    /// `re_evaluate_compute` call it with no node list.
    ///
    /// # Safety
    ///
    /// As [`Self::reset`].
    pub unsafe fn resolve_geometries(&self, p: *mut c_void) -> bool {
        // SAFETY: the caller guarantees the partition and the run.
        unsafe { (self.resolve_geometries)(p, 0, std::ptr::null(), 0, false, false) != 0 }
    }

    /// `DCM2_idimension_system::prepare_for_resolve(0, null, false, false)` (0x64eaf0), the first step of
    /// `resolve_geometries`.
    ///
    /// # Safety
    ///
    /// As [`Self::reset`].
    pub unsafe fn prepare_for_resolve(&self, p: *mut c_void) -> bool {
        // SAFETY: the caller guarantees the partition and the run.
        unsafe { (self.prepare_for_resolve)(p, 0, std::ptr::null(), false, false) != 0 }
    }

    /// `DCM2_idimension_system::resolve_more(global)` (0x64a0a0).
    ///
    /// # Safety
    ///
    /// As [`Self::reset`].
    pub unsafe fn resolve_more(&self, p: *mut c_void, global: bool) -> bool {
        // SAFETY: the caller guarantees the partition and the run.
        unsafe { (self.resolve_more)(p, global) != 0 }
    }
}
