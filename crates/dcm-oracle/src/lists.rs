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
use crate::transform::{TransformValue, Transforms};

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
pub(crate) unsafe fn field(base: *const u8, offset: usize) -> *const u8 {
    // SAFETY: the caller guarantees the field.
    unsafe { base.add(offset).cast::<*const u8>().read() }
}

/// Return the nodes of a circular list of the original, from the head. A null list gives no node. O(n).
///
/// # Safety
///
/// `list` must be null or an active`DCM2_node_list` of the original.
pub(crate) unsafe fn walk(list: *const u8) -> Vec<*const u8> {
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

/// Return the scenario id of a g node of the port, or [`NO_ID`]. A split child (of a radius split, of
/// `split_angular`, or of `make_split_child`, 0x9c06d0) and a part child give [`NO_ID`], as in the original: the
/// geometry of the child has the application pointer of its parent, but the child is not a node of the scenario.
#[must_use]
pub fn port_g_id(system: &System<PortApp>, g: Id<GNode>) -> u32 {
    let node = &system.g_nodes[g];
    if node.original.is_some() || node.part_parent.is_some() || system.split_nodes.parent.contains_key(&g) {
        return NO_ID;
    }
    let app = system.geometry(g).app;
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
    /// The flag word +372. Bit 0 makes `reset_for_compute` (0x5b4eb0) write the identity into the slot of the state.
    pub flags_372: u32,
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
        writeln!(f, "    cached {} flags +372 {:#x}", bits(&self.cached), self.flags_372)?;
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
        let flags_372 = geometry.add(372).cast::<u32>().read();
        Ok(GeometryState {
            slots,
            rigid,
            cached,
            flags_372,
        })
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
    let geometry = system.geometry(g);
    let cached = match geometry.cached {
        Some(GeometryValue::Point { position }) => vec![position.x, position.y],
        Some(GeometryValue::Line { point, direction }) => vec![point.x, point.y, direction.x, direction.y],
        Some(GeometryValue::Circle { centre, radius }) => vec![centre.x, centre.y, radius],
        Some(GeometryValue::Pattern { axis, value, .. }) => vec![axis.x, axis.y, value],
        Some(GeometryValue::Ellipse {
            centre,
            direction,
            major_radius,
            minor_radius,
        }) => vec![centre.x, centre.y, direction.x, direction.y, major_radius, minor_radius],
        Some(GeometryValue::Pattern2d { values, .. }) => values.to_vec(),
        // The reader of the original gives no cached values for the types 4, 5, and 6.
        Some(GeometryValue::Spline | GeometryValue::Conic | GeometryValue::Parametric) | None => Vec::new(),
        Some(GeometryValue::RelativeTransform { .. }) => {
            panic!("a cached value of a relative transform (0x94a2b0) comes with task B.4")
        }
    };
    GeometryState {
        slots: geometry.slots.slots.each_ref().map(TransformValue::from_core),
        rigid: geometry.slots.rigid.as_ref().map(TransformValue::from_core),
        cached,
        flags_372: geometry.flags_372,
    }
}

/// The byte offset of the pointer to the g2 globals in a geometry. The dword at +0 of the g2 globals is the
/// apply-transforms state.
const GEOMETRY_G2: usize = 8;
/// The byte offset of the bond list (h nodes) in a g node.
const G_BONDS: usize = 168;
/// The vtable slot of `value(bool)` of a geometry (`DCM2_geometry::value`, 0x5b0f50).
const SLOT_VALUE: usize = 169;
/// The vtable slot of `direction(bool, bool)` of a geometry (`DCM2_geometry::direction`, 0x5b0bd0).
const SLOT_DIRECTION: usize = 172;

/// The mangled names of the functions of [`GeometryCalls`].
mod geometry_names {
    /// `DCM2_geometry::transform(DCM2_transform_2d*) const`
    pub const TRANSFORM: &str = "_ZNK13DCM2_geometry9transformEP17DCM2_transform_2d";
    /// `DCM2_g_node::root_number() const`
    pub const ROOT_NUMBER: &str = "_ZNK11DCM2_g_node11root_numberEv";
    /// `DCM2_rigid_set_g_g_compute(DCM2_h_node*, DCM2_h_node*, int, bool, bool, DCM2_transform_2d*,
    /// DCM2_star_set_base*, bool)`
    pub const RIGID_SET_G_G_COMPUTE: &str =
        "_Z26DCM2_rigid_set_g_g_computeP11DCM2_h_nodeS0_ibbP17DCM2_transform_2dP18DCM2_star_set_baseb";
}

/// The signature of `value(bool)` (slot 169): the result memory first.
type ValueFn = unsafe extern "C" fn(*mut [f64; 2], *const c_void, bool) -> *mut [f64; 2];
/// The signature of `direction(bool, bool)` (slot 172): the result memory first.
type DirectionFn = unsafe extern "C" fn(*mut [f64; 2], *const c_void, bool, bool) -> *mut [f64; 2];

/// Typed pointers to the geometry functions of the original that the transform probe calls. Call them only while a
/// run of the original is active.
#[derive(Clone, Copy, Debug)]
pub struct GeometryCalls {
    /// [`geometry_names::TRANSFORM`]
    transform: unsafe extern "C" fn(*const c_void, *mut c_void),
    /// [`geometry_names::ROOT_NUMBER`]
    root_number: unsafe extern "C" fn(*const c_void) -> i32,
    /// [`geometry_names::RIGID_SET_G_G_COMPUTE`]
    rigid_set_g_g_compute:
        unsafe extern "C" fn(*mut c_void, *mut c_void, i32, bool, bool, *mut c_void, *mut c_void, bool) -> i32,
}

impl GeometryCalls {
    /// Find the functions in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If the `.symtab` cannot be read, or if a symbol is missing.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY (each field): the signature comes from the decompiled text of the function.
        unsafe {
            Ok(Self {
                transform: l.function(geometry_names::TRANSFORM)?,
                root_number: l.function(geometry_names::ROOT_NUMBER)?,
                rigid_set_g_g_compute: l.function(geometry_names::RIGID_SET_G_G_COMPUTE)?,
            })
        }
    }

    /// Set the apply-transforms state of the g2 globals of the geometry of `g`, and return the old state.
    ///
    /// # Safety
    ///
    /// `g` must be an active g node of the original with a geometry.
    pub unsafe fn set_apply_state(g: *const c_void, state: i32) -> i32 {
        // SAFETY: the caller guarantees the node. The geometry holds a pointer to the active g2 globals at +8.
        unsafe {
            let g2 = field(field(g.cast(), G_GEOMETRY), GEOMETRY_G2).cast_mut().cast::<i32>();
            std::mem::replace(&mut *g2, state)
        }
    }

    /// Write the values of a transform slot of the geometry of `g`. The scale object does not change, thus `value`
    /// must have the scale kind of the slot.
    ///
    /// # Safety
    ///
    /// As [`Self::set_apply_state`].
    ///
    /// # Panics
    ///
    /// If `k` is not a slot (0 to 4), or if the scale kinds are different.
    ///
    /// # Errors
    ///
    /// If the scale object of the slot has an unknown kind.
    pub unsafe fn write_slot(g: *const c_void, k: usize, value: &TransformValue) -> Result<(), Error> {
        assert!(k < 5, "a geometry has the transform slots 0 to 4");
        // SAFETY: the caller guarantees the node. Slot k is a `DCM2_transform_2d` at +56 + 56·k: offset 1 (+0),
        // offset 2 (+8), the scale (+16), c (+24), s (+32), tx (+40), and ty (+48).
        unsafe {
            let slot = field(g.cast(), G_GEOMETRY).add(GEOMETRY_SLOTS * (k + 1)).cast_mut();
            let old = TransformValue::read(slot.cast())?;
            assert_eq!(
                old.scale.kind(),
                value.scale.kind(),
                "write_slot keeps the scale object of the slot"
            );
            for (offset, v) in [
                (0, value.offset_1),
                (8, value.offset_2),
                (24, value.c),
                (32, value.s),
                (40, value.tx),
                (48, value.ty),
            ] {
                slot.add(offset).cast::<f64>().write(v);
            }
        }
        Ok(())
    }

    /// `DCM2_geometry::transform(T)` (0x5b4480) on the geometry of `g`: the transform of the present state.
    ///
    /// # Safety
    ///
    /// As [`Self::set_apply_state`], in an active run.
    ///
    /// # Errors
    ///
    /// If the result has a scale of an unknown kind.
    pub unsafe fn transform(&self, transforms: &Transforms, g: *const c_void) -> Result<TransformValue, Error> {
        // SAFETY: the caller guarantees the node and the run. The function assigns a transform to `t`.
        unsafe {
            let mut t = transforms.make(&TransformValue::IDENTITY);
            (self.transform)(field(g.cast(), G_GEOMETRY).cast(), t.as_mut_ptr());
            t.value()
        }
    }

    /// The virtual `value(true)` (slot 169) and `direction(true, true)` (slot 172) of the geometry of `g`: the
    /// position and the direction in the present state.
    ///
    /// # Safety
    ///
    /// As [`Self::transform`].
    #[must_use]
    pub unsafe fn value_and_direction(g: *const c_void) -> ([f64; 2], [f64; 2]) {
        // SAFETY: the caller guarantees the node and the run. The vtable of the geometry has the two slots.
        unsafe {
            let geometry = field(g.cast(), G_GEOMETRY);
            let vtable = field(geometry, 0).cast::<*const c_void>();
            let value: ValueFn = std::mem::transmute(vtable.add(SLOT_VALUE).read());
            let direction: DirectionFn = std::mem::transmute(vtable.add(SLOT_DIRECTION).read());
            let (mut p, mut d) = ([0.0; 2], [0.0; 2]);
            value(&raw mut p, geometry.cast(), true);
            direction(&raw mut d, geometry.cast(), true, true);
            (p, d)
        }
    }

    /// Return the h nodes of the bond list (+168) of `g`, from the head.
    ///
    /// # Safety
    ///
    /// As [`Self::set_apply_state`].
    #[must_use]
    pub unsafe fn bonds(g: *const c_void) -> Vec<*mut c_void> {
        // SAFETY: the caller guarantees the node. Its bond list is null or an active list.
        unsafe { walk(field(g.cast(), G_BONDS)) }
            .into_iter()
            .map(|h| h.cast_mut().cast())
            .collect()
    }

    /// `DCM2_g_node::root_number()` on `g`.
    ///
    /// # Safety
    ///
    /// As [`Self::transform`].
    #[must_use]
    pub unsafe fn root_number(&self, g: *const c_void) -> i32 {
        // SAFETY: as the caller guarantees.
        unsafe { (self.root_number)(g) }
    }

    /// `DCM2_rigid_set_g_g_compute(h1, h2, root, prop, false, &T, null, false)` (0x2fad50), as `DCM2_g_g_g_compute`
    /// calls it. The result is the status and T. The function does not move the node.
    ///
    /// # Safety
    ///
    /// `h1` and `h2` must be two bonds of one active g node, in an active run.
    ///
    /// # Errors
    ///
    /// If T has a scale of an unknown kind.
    pub unsafe fn rigid_set_g_g_compute(
        &self,
        transforms: &Transforms,
        h1: *mut c_void,
        h2: *mut c_void,
        root: i32,
        prop: bool,
    ) -> Result<(i32, TransformValue), Error> {
        // SAFETY: as the caller guarantees. T is an identity transform of the original.
        unsafe {
            let mut t = transforms.make(&TransformValue::IDENTITY);
            let status =
                (self.rigid_set_g_g_compute)(h1, h2, root, prop, false, t.as_mut_ptr(), std::ptr::null_mut(), false);
            Ok((status, t.value()?))
        }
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
    /// `DCM2_idimension_system::reset_for_compute(bool)`
    pub const RESET_FOR_COMPUTE: &str = "_ZN22DCM2_idimension_system17reset_for_computeEb";
    /// `DCM2_idimension_system::initialise_step_handlers(bool)`
    pub const INITIALISE_STEP_HANDLERS: &str = "_ZN22DCM2_idimension_system24initialise_step_handlersEb";
    /// `DCM2_idimension_system::compute_resolved(bool, bool, bool)`
    pub const COMPUTE_RESOLVED: &str = "_ZN22DCM2_idimension_system16compute_resolvedEbbb";
    /// `DCM2_idimension_system::pre_process_constraints()`
    pub const PRE_PROCESS_CONSTRAINTS: &str = "_ZN22DCM2_idimension_system23pre_process_constraintsEv";
    /// `DCM2_g_node::resolve(DCM2_g_node_list*, DCM2_g_node_list*, DCM2_d_node_list*)`
    pub const RESOLVE_NODE: &str = "_ZN11DCM2_g_node7resolveEP16DCM2_g_node_listS1_P16DCM2_d_node_list";
    /// `DCM2_g_node::split_radius(DCM2_g_node_list*, DCM2_d_node_list*)`
    pub const SPLIT_RADIUS: &str = "_ZN11DCM2_g_node12split_radiusEP16DCM2_g_node_listP16DCM2_d_node_list";
    /// The vtable of `DCM2_radius_g_node`. The vptr of an object is the vtable + 16.
    pub const RADIUS_VTABLE: &str = "_ZTV18DCM2_radius_g_node";
    /// The vtable of `DCM2_resolved_set`. The vptr of an object is the vtable + 16.
    pub const RESOLVED_SET_VTABLE: &str = "_ZTV17DCM2_resolved_set";
}

/// The facts of a node resolve of the original that the split probe reads.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SplitFacts {
    /// The resolvable code (g node +288) that `resolve` selected
    pub code: i32,
    /// The count of the nodes of the system dimension list (+144) of the partition
    pub system_dimensions: usize,
    /// For the head of the resolved list: `None` if the list is empty, `Some(None)` if the node is not a
    /// `DCM2_radius_g_node`, and `Some(Some(b))` for a split child, with `b` true if its parent (+528) is the node
    pub resolved_head: Option<Option<bool>>,
    /// For the head of the resolved list: `true` if it is a `DCM2_resolved_set` (the class that `resolve_set`,
    /// 0x90f160, makes), with the geometry type (geometry +24) and the set type (+544)
    pub resolved_set_head: Option<(bool, i32, i32)>,
}

/// The byte offsets of the lists of a partition that `DCM2_g_node::resolve` takes: R (`resolved_list`), U
/// (`unknown_list`), and D (`system_dimension_list`).
const RESOLVE_LISTS: [usize; 3] = [72, 56, 144];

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
    /// [`names::RESET_FOR_COMPUTE`]
    reset_for_compute: unsafe extern "C" fn(*mut c_void, bool) -> u8,
    /// [`names::INITIALISE_STEP_HANDLERS`]
    initialise_step_handlers: unsafe extern "C" fn(*mut c_void, bool) -> u8,
    /// [`names::COMPUTE_RESOLVED`]
    compute_resolved: unsafe extern "C" fn(*mut c_void, bool, bool, bool) -> u8,
    /// [`names::PRE_PROCESS_CONSTRAINTS`]
    pre_process_constraints: unsafe extern "C" fn(*mut c_void),
    /// [`names::RESOLVE_NODE`] on a g node: R, U, and D
    resolve_node: unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void, *mut c_void) -> u8,
    /// [`names::SPLIT_RADIUS`] on a g node: U and D. The result is the split child.
    split_radius: unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> *mut c_void,
    /// The vptr of a `DCM2_radius_g_node`: [`names::RADIUS_VTABLE`] + 16
    radius_vptr: usize,
    /// The vptr of a `DCM2_resolved_set`: [`names::RESOLVED_SET_VTABLE`] + 16
    resolved_set_vptr: usize,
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
                reset_for_compute: l.function(names::RESET_FOR_COMPUTE)?,
                initialise_step_handlers: l.function(names::INITIALISE_STEP_HANDLERS)?,
                compute_resolved: l.function(names::COMPUTE_RESOLVED)?,
                pre_process_constraints: l.function(names::PRE_PROCESS_CONSTRAINTS)?,
                resolve_node: l.function(names::RESOLVE_NODE)?,
                split_radius: l.function(names::SPLIT_RADIUS)?,
                radius_vptr: l.address(names::RADIUS_VTABLE)? + 16,
                resolved_set_vptr: l.address(names::RESOLVED_SET_VTABLE)? + 16,
            })
        }
    }

    /// `DCM2_g_node::split_radius(U, D)` (0x902ac0) of the g node `g` with the lists of the partition `p`.
    ///
    /// # Safety
    ///
    /// As [`Self::resolve_node`].
    pub unsafe fn split_radius(&self, p: *mut c_void, g: *mut c_void) {
        // SAFETY: as `resolve_node`.
        unsafe {
            let [_, u, d] = RESOLVE_LISTS.map(|offset| field(p.cast(), offset).cast_mut().cast());
            (self.split_radius)(g, u, d);
        }
    }

    /// Read the [`SplitFacts`] of the g node `g` in the partition `p`. O(n) in the system dimensions.
    ///
    /// # Safety
    ///
    /// `p` must be an active partition of the original and `g` an active g node, in an active run.
    #[must_use]
    pub unsafe fn split_facts(&self, p: *mut c_void, g: *mut c_void) -> SplitFacts {
        // SAFETY: the g node holds its code at +288. The partition holds R at +72 and D at +144. A list holds its
        // head at +8. A `DCM2_radius_g_node` (0x218 bytes) holds its parent at +528. The vptr test comes before the
        // read of +528.
        unsafe {
            let code = g.cast::<u8>().add(288).cast::<i32>().read();
            let system_dimensions = walk(field(p.cast(), 144)).len();
            let resolved = field(p.cast(), 72);
            let head = field(resolved, 8);
            let resolved_head = (!head.is_null()).then(|| {
                let vptr = head.cast::<usize>().read();
                (vptr == self.radius_vptr).then(|| field(head, 528) == g.cast_const().cast())
            });
            // A g node holds its geometry at +208, and a geometry holds its type at +24. A `DCM2_resolved_set` (0x230
            // bytes) holds its set type at +544.
            let resolved_set_head = (!head.is_null()).then(|| {
                let set = head.cast::<usize>().read() == self.resolved_set_vptr;
                let kind = field(head, 208).cast::<u8>().add(24).cast::<i32>().read();
                let set_type = if set {
                    head.cast::<u8>().add(544).cast::<i32>().read()
                } else {
                    -1
                };
                (set, kind, set_type)
            });
            SplitFacts {
                code,
                system_dimensions,
                resolved_head,
                resolved_set_head,
            }
        }
    }

    /// `DCM2_g_node::resolve(R, U, D)` (slot 174, 0x90f230) of the g node `g` with the lists of the partition `p`.
    /// The result is the result of the function.
    ///
    /// # Safety
    ///
    /// `p` must be an active partition of the original, and `g` an active g node of its unknown list, in an active
    /// run.
    pub unsafe fn resolve_node(&self, p: *mut c_void, g: *mut c_void) -> bool {
        // SAFETY: the partition holds the three lists at the offsets of `RESOLVE_LISTS`. The caller guarantees the
        // node and the run.
        unsafe {
            let [r, u, d] = RESOLVE_LISTS.map(|offset| field(p.cast(), offset).cast_mut().cast());
            (self.resolve_node)(g, r, u, d) != 0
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

    /// `DCM2_idimension_system::pre_process_constraints()` (0x644050), step 4 of `prepare_for_resolve`.
    ///
    /// # Safety
    ///
    /// As [`Self::reset`].
    pub unsafe fn pre_process_constraints(&self, p: *mut c_void) {
        // SAFETY: the caller guarantees the partition and the run.
        unsafe { (self.pre_process_constraints)(p) };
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

    /// `DCM2_idimension_system::reset_for_compute(a1)` (0x638420), then `initialise_step_handlers(true)`
    /// (0x635df0), then `compute_resolved(false, false, false)` (0x64c890), as the post mode of path B calls them
    /// (notes section 26.1). The result is the result of each function. The caller sets the apply-transforms state.
    ///
    /// # Safety
    ///
    /// As [`Self::reset`].
    pub unsafe fn compute_steps(&self, p: *mut c_void, a1: bool) -> [bool; 3] {
        // SAFETY: the caller guarantees the partition and the run.
        unsafe {
            [
                (self.reset_for_compute)(p, a1) != 0,
                (self.initialise_step_handlers)(p, true) != 0,
                (self.compute_resolved)(p, false, false, false) != 0,
            ]
        }
    }

    /// `reset(false, true, false, false)` (0x641bd0) on each partition of `ds`, in the stack order. Call it at the end
    /// of each probe that calls a step of a partition solve, after the last read and before the delete of the system.
    /// O(n) in the nodes.
    ///
    /// The reset calls `clean_up_nodes` (0x640850). That function erases the internal d nodes of the list +144, and
    /// `DCM2_direction_alignment_table::clean_up` (0x3b9ed0) erases the direction alignment nodes of the type classes.
    /// In a public solve, `prepare` (0x6413f0) of the next solve calls the reset. Without this step, the delete of the
    /// system can read memory that it released before. Refer to the module text of `tests/lists.rs`.
    ///
    /// # Safety
    ///
    /// `ds` must be an active system of the original, in an active run.
    pub unsafe fn prepare_for_delete(&self, ds: *mut c_void) {
        // SAFETY: the caller guarantees the system and the run, thus each partition is active.
        unsafe {
            for p in original_partitions(ds).into_iter().rev() {
                self.reset(p, false, true, false, false);
            }
        }
    }
}

/// The counts of a `DCM2_resolving_util` of the original after `stack_active` and `count_active` (notes section
/// 108.2). The names and the order are the names and the order of `dcm_core::system::resolve::ResolvingUtil`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct UtilCounts {
    /// The count of the bonds of the util stack (+1048)
    pub bonds: usize,
    /// c75 (+1068)
    pub c75: i32,
    /// c80 (+1072)
    pub c80: i32,
    /// c7x (+1076)
    pub c7x: i32,
    /// dof (+1080)
    pub dof: i32,
    /// pos (+1084)
    pub pos: i32,
    /// ang (+1088)
    pub ang: i32,
    /// int (+1092)
    pub int: i32,
    /// D (+1096)
    pub d: i32,
    /// Ac (+1100)
    pub ac: i32,
    /// C (+1104)
    pub c: i32,
    /// V (+1108)
    pub v: i32,
    /// Er (+1112)
    pub er: i32,
    /// Dep (+1116)
    pub dep: i32,
    /// p1 (+1132)
    pub p1: i32,
    /// p2 (+1136)
    pub p2: i32,
    /// e2 (+1144)
    pub e2: i32,
    /// Ic (+1148)
    pub ic: i32,
    /// St (+1152)
    pub st: i32,
}

/// The size of a `DCM2_resolving_util` in bytes: the last field is the dword +1156.
const UTIL_SIZE: usize = 1160;

/// The mangled names of the functions of `DCM2_resolving_util`.
mod util_names {
    /// `DCM2_resolving_util::DCM2_resolving_util(DCM2_g_node*)` (0x9226d0)
    pub const NEW: &str = "_ZN19DCM2_resolving_utilC1EP11DCM2_g_node";
    /// `DCM2_resolving_util::stack_active(stack<DCM2_h_node*, 128>*)` (0x922ab0)
    pub const STACK_ACTIVE: &str =
        "_ZN19DCM2_resolving_util12stack_activeEPN6DCubed4dcm26d3_stl2v12X15stackIP11DCM2_h_nodeLm128EEE";
    /// `DCM2_resolving_util::count_active()` (0x923070)
    pub const COUNT_ACTIVE: &str = "_ZN19DCM2_resolving_util12count_activeEv";
    /// `DCM2_g_node::resolvable(DCM2_g_node**, stack*, bool, stack*)` (0x283490): slot 4 of the node data (+120)
    pub const RESOLVABLE: &str =
        "_ZN11DCM2_g_node10resolvableEPPS_PN6DCubed4dcm26d3_stl2v12X15stackIP11DCM2_h_nodeLm128EEEbSB_";
    /// `DCM2_g_node::resolvable_as_set_member(DCM2_resolvable_set_bond_type, DCM2_g_node**)` (0x901050)
    pub const AS_SET_MEMBER: &str = "_ZN11DCM2_g_node24resolvable_as_set_memberE29DCM2_resolvable_set_bond_typePPS_";
}

/// Typed pointers to the functions of `DCM2_resolving_util` of the original, which step 14 of `resolvable`
/// (0x90a110) calls first.
#[derive(Clone, Copy, Debug)]
pub struct UtilCalls {
    /// [`util_names::NEW`]: the util, then the g node
    new: unsafe extern "C" fn(*mut c_void, *mut c_void),
    /// [`util_names::STACK_ACTIVE`]: the util, then a stack or null
    stack_active: unsafe extern "C" fn(*mut c_void, *mut c_void) -> i64,
    /// [`util_names::COUNT_ACTIVE`]
    count_active: unsafe extern "C" fn(*mut c_void) -> i64,
    /// [`util_names::RESOLVABLE`]: the g node, alt, the stack, want, and the bonds
    resolvable: unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void, bool, *mut c_void) -> i32,
    /// [`util_names::AS_SET_MEMBER`]: the g node, the set bond type, and alt
    as_set_member: unsafe extern "C" fn(*mut c_void, i32, *mut c_void) -> bool,
}

impl UtilCalls {
    /// Find the functions in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If the `.symtab` cannot be read, or if a symbol is missing.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY (each field): the signature comes from the decompiled text of the function.
        unsafe {
            Ok(Self {
                new: l.function(util_names::NEW)?,
                stack_active: l.function(util_names::STACK_ACTIVE)?,
                count_active: l.function(util_names::COUNT_ACTIVE)?,
                resolvable: l.function(util_names::RESOLVABLE)?,
                as_set_member: l.function(util_names::AS_SET_MEMBER)?,
            })
        }
    }

    /// `resolvable_as_set_member(kind, null)` of the g node `g` for the set bond types 0 to 3. With no alt,
    /// `resolvable_within_set` (0x9014c0) calls `check_set_resolvable` for a type only if this result is `true`.
    ///
    /// # Safety
    ///
    /// `g` must be an active g node of the original, in an active run.
    #[must_use]
    pub unsafe fn as_set_member(&self, g: *mut c_void) -> [bool; 4] {
        // SAFETY: the caller guarantees the node and the run.
        [0, 1, 2, 3].map(|kind| unsafe { (self.as_set_member)(g, kind, std::ptr::null_mut()) })
    }

    /// R(x) of the notes: `resolvable(null, null, true, null)` of the g node `g`. The result is the code and the set
    /// bond type (+292) after the call. The call clears the mask 0x1000000 of +488 and writes +292.
    ///
    /// # Safety
    ///
    /// `g` must be an active g node of the original, in an active run.
    #[must_use]
    pub unsafe fn resolvable_code(&self, g: *mut c_void) -> (i32, i32) {
        let null = std::ptr::null_mut();
        // SAFETY: the caller guarantees the node and the run. The node holds the set bond type at +292.
        unsafe {
            let code = (self.resolvable)(g, null, null, true, null);
            (code, g.cast::<u8>().add(292).cast::<i32>().read())
        }
    }

    /// Make a util of the g node `g`, then call `stack_active(null)` and `count_active`, as `resolvable` does with
    /// no bond argument. The result is the counts of the util. O(n) in the active bonds.
    ///
    /// The util holds pointers to its own stack buffer (+8), thus it stays in one heap buffer that does not move. The
    /// stack holds a maximum of 128 bonds without an allocation, thus a destructor is not necessary.
    ///
    /// # Safety
    ///
    /// `g` must be an active g node of the original with less than 128 active bonds, in an active run.
    #[must_use]
    pub unsafe fn counts(&self, g: *mut c_void) -> UtilCounts {
        let mut buffer = vec![0_u64; UTIL_SIZE.div_ceil(8)];
        let util = buffer.as_mut_ptr().cast::<c_void>();
        // SAFETY: the buffer holds `UTIL_SIZE` bytes with the alignment 8. The caller guarantees the node and the
        // run. A null stack makes `stack_active` push only to the util (decompiled line 42 of 0x922ab0).
        unsafe {
            (self.new)(util, g);
            (self.stack_active)(util, std::ptr::null_mut());
            (self.count_active)(util);
            let base = util.cast::<u8>();
            let dword = |offset: usize| base.add(offset).cast::<i32>().read();
            UtilCounts {
                bonds: base.add(1048).cast::<usize>().read(),
                c75: dword(1068),
                c80: dword(1072),
                c7x: dword(1076),
                dof: dword(1080),
                pos: dword(1084),
                ang: dword(1088),
                int: dword(1092),
                d: dword(1096),
                ac: dword(1100),
                c: dword(1104),
                v: dword(1108),
                er: dword(1112),
                dep: dword(1116),
                p1: dword(1132),
                p2: dword(1136),
                e2: dword(1144),
                ic: dword(1148),
                st: dword(1152),
            }
        }
    }
}

/// Return the [`UtilCounts`] of the port for the g node `g`: `resolving_util` (the constructor, `stack_active`, and
/// `count_active` of the original). O(n) in the active bonds.
#[must_use]
pub fn port_util_counts(system: &System<PortApp>, g: Id<GNode>) -> UtilCounts {
    let u = system.resolving_util(g);
    UtilCounts {
        bonds: u.bonds.len(),
        c75: u.c75,
        c80: u.c80,
        c7x: u.c7x,
        dof: u.dof,
        pos: u.pos,
        ang: u.ang,
        int: u.int,
        d: u.d,
        ac: u.ac,
        c: u.c,
        v: u.v,
        er: u.er,
        dep: u.dep,
        p1: u.p1,
        p2: u.p2,
        e2: u.e2,
        ic: u.ic,
        st: u.st,
    }
}

/// The root fields of a d node and of its dimension data, which `DCM2_dynamic_root_update` (0x439b20) reads and
/// writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct RootFields {
    /// `circle_root(0)` and `circle_root(1)` (d node +240 and +244)
    pub circle_roots: [i32; 2],
    /// The two roots of the dimension data (dd +100 and +104)
    pub roots: [i32; 2],
    /// The two half spaces of the dimension data (dd +92 and +96)
    pub half_spaces: [i32; 2],
    /// The flag word of the dimension data (dd +120)
    pub flags: u32,
}

/// The byte offset of `circle_root(0)` in a d node. `circle_root(1)` follows at +244.
const D_CIRCLE_ROOTS: usize = 240;
/// The vtable slot of `dimension_data()` of a d node (slot 40).
const SLOT_DIMENSION_DATA: usize = 40;
/// The byte offsets of the half spaces (+92), the roots (+100), and the flag word (+120) of a dimension data.
const DATA_HALF_SPACES: usize = 92;
/// The byte offset of the two roots of a dimension data.
const DATA_ROOTS: usize = 100;
/// The byte offset of the flag word of a dimension data.
const DATA_FLAGS: usize = 120;

/// The mangled name of `DCM2_dynamic_root_update(DCM2_d_node*)` (0x439b20).
const DYNAMIC_ROOT_UPDATE: &str = "_Z24DCM2_dynamic_root_updateP11DCM2_d_node";

/// A typed pointer to `DCM2_dynamic_root_update` of the original, with the reads and writes of [`RootFields`]. Call
/// it only while a run of the original is active.
#[derive(Clone, Copy, Debug)]
pub struct RootUpdateCalls {
    /// [`DYNAMIC_ROOT_UPDATE`]
    dynamic_root_update: unsafe extern "C" fn(*mut c_void),
}

impl RootUpdateCalls {
    /// Find the function in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If the `.symtab` cannot be read, or if the symbol is missing.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY: the signature comes from the decompiled text of the function.
        unsafe {
            Ok(Self {
                dynamic_root_update: l.function(DYNAMIC_ROOT_UPDATE)?,
            })
        }
    }

    /// Return the dimension data of `d`: the virtual slot 40 (`dimension_data`).
    ///
    /// # Safety
    ///
    /// `d` must be an active d node of the original with dimension data.
    unsafe fn data(d: *mut c_void) -> *mut u8 {
        // SAFETY: the caller guarantees the node. Its vtable has the slot 40.
        unsafe {
            let vtable = d.cast::<*const *const c_void>().read();
            let slot: unsafe extern "C" fn(*mut c_void) -> *mut u8 =
                std::mem::transmute(vtable.add(SLOT_DIMENSION_DATA).read());
            slot(d)
        }
    }

    /// Read the root fields of `d`.
    ///
    /// # Safety
    ///
    /// As `data`.
    #[must_use]
    pub unsafe fn read(d: *mut c_void) -> RootFields {
        // SAFETY: the caller guarantees the node. The offsets come from the decompiled text of 0x439b20.
        unsafe {
            let data = Self::data(d);
            let node = d.cast::<u8>();
            RootFields {
                circle_roots: node.add(D_CIRCLE_ROOTS).cast::<[i32; 2]>().read_unaligned(),
                roots: data.add(DATA_ROOTS).cast::<[i32; 2]>().read_unaligned(),
                half_spaces: data.add(DATA_HALF_SPACES).cast::<[i32; 2]>().read_unaligned(),
                flags: data.add(DATA_FLAGS).cast::<u32>().read_unaligned(),
            }
        }
    }

    /// Write the root fields of `d`.
    ///
    /// # Safety
    ///
    /// As `data`.
    pub unsafe fn write(d: *mut c_void, fields: &RootFields) {
        // SAFETY: as `read`.
        unsafe {
            let data = Self::data(d);
            let node = d.cast::<u8>();
            node.add(D_CIRCLE_ROOTS)
                .cast::<[i32; 2]>()
                .write_unaligned(fields.circle_roots);
            data.add(DATA_ROOTS).cast::<[i32; 2]>().write_unaligned(fields.roots);
            data.add(DATA_HALF_SPACES)
                .cast::<[i32; 2]>()
                .write_unaligned(fields.half_spaces);
            data.add(DATA_FLAGS).cast::<u32>().write_unaligned(fields.flags);
        }
    }

    /// Return the byte g2 globals +138 (the root writes) that `DCM2_dynamic_root_update` reads for `d`: d node +120
    /// gives the first bond, bond +8 and +24 give its g node, and g node +56 and +256 give the g2 globals.
    ///
    /// # Safety
    ///
    /// As `data`.
    #[must_use]
    pub unsafe fn root_writes(d: *mut c_void) -> bool {
        // SAFETY: the caller guarantees the node. The chain comes from 0x439b49 and 0x439b9b.
        unsafe {
            let bond = field(d.cast(), 120);
            let g = field(field(bond, 8), 24);
            let g2 = field(field(g, 56), 256);
            g2.add(138).read() != 0
        }
    }

    /// `DCM2_dynamic_root_update(d)` (0x439b20).
    ///
    /// # Safety
    ///
    /// `d` must be an active d node of the original, in an active run.
    pub unsafe fn update(&self, d: *mut c_void) {
        // SAFETY: as the caller guarantees.
        unsafe { (self.dynamic_root_update)(d) }
    }
}

/// Return the d node of the port that has the scenario id `id`. O(n) in the d nodes.
#[must_use]
pub fn port_d_node(system: &System<PortApp>, id: u32) -> Option<Id<DNode>> {
    system
        .d_nodes
        .iter()
        .find(|(_, node)| app_id(std::ptr::without_provenance(node.app.addr())) == Some(id))
        .map(|(d, _)| d)
}

/// Read the root fields of a d node of the port.
#[must_use]
pub fn port_root_fields(system: &System<PortApp>, d: Id<DNode>) -> RootFields {
    let node = &system.d_nodes[d];
    RootFields {
        circle_roots: node.circle_roots,
        roots: node.data.roots,
        half_spaces: node.data.half_spaces,
        flags: node.data.flags,
    }
}

/// Write the root fields of a d node of the port.
pub fn write_port_root_fields(system: &mut System<PortApp>, d: Id<DNode>, fields: &RootFields) {
    let node = &mut system.d_nodes[d];
    node.circle_roots = fields.circle_roots;
    node.data.roots = fields.roots;
    node.data.half_spaces = fields.half_spaces;
    node.data.flags = fields.flags;
}
