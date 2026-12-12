//! The edits of the application: `add_g`, `fix`, and the partition reset, with the geometry reads (notes
//! sections 96, 97, and 110).
//!
//! Each function names its original. The callbacks occur in the order of the original. The core keeps ids
//! across each callback, and reads the arena again after it.

use d3u::geom::Vec2;
use dcm_types::AppPtr;
use dcm_types::enums::GNodeStatus;
use dcm_types::ffi;

use dcm_frustum::app::Application;

use super::balance::{BalanceInfo, rigid_body_freedoms};
use super::nodes::{FixedState, GNode, Geometry};
use super::set_node::SetKind;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::{convert_not_consistent, g_node_status_of};
use crate::options::keys;

/// The key of option 10000 (`FCACHEING`).
const CACHEING: i32 = 10000;

/// The internal status `UNKNOWN`.
const UNKNOWN: i32 = 16;

/// `convert_to_ext_status(v)` (0x5b08f0): the public form of an under-defined bit set. The disassembly gives
/// `v > 0 ? v & 0x7FFFFF : 0` with a signed test (the decompiled text is wrong).
#[must_use]
pub fn convert_to_ext_status(v: i32) -> i32 {
    if v > 0 { v & 0x7F_FFFF } else { 0 }
}

/// The index of the s-node status slot for an apply-transforms state: `DCM2_s_node::status` (0x9d6f90) and
/// `set_status` (0x9d6660). 2 for the states 7, 8, and 9. 1 for 2, 5, 6, 12, and 13. 0 for all other values.
#[must_use]
pub fn status_slot(state: i32) -> usize {
    match state {
        7..=9 => 2,
        2 | 5 | 6 | 12 | 13 => 1,
        _ => 0,
    }
}

/// The `DCM2_constraint_balance_info(0, 0, 0, 0, 0, 1, 1, g, n, l, 0, 0)` (constructor 0x3008c0) that the partition
/// `add_g` (0x6505a9) makes for a new node with the geometry `geometry`. O(1).
///
/// The disassembly gives a1 thru a5 = 0 in the registers, and a6 = a7 = 1 on the stack: the classes (+20) and the g
/// nodes (+24) are 1. n is `true` if the type bit has a bit of 0xA703800, and l is `true` if the type is 0 or 1 (an
/// unsigned test). The last rigid freedoms (+28) are slot 89 (`rigid_body_freedoms`, 0x5e6230) of a geometry, else 0.
/// Measured for a point: {classes 1, g nodes 1, last rigid 2, n `false`, l `true`}.
fn new_node_balance_info(geometry: &Geometry) -> BalanceInfo {
    let no_geometry = geometry.is_not_geometry();
    BalanceInfo {
        constraints: 0,
        internal: 0,
        rows: 0,
        fixed_rigid: 0,
        system_fixed_rigid: 0,
        classes: 1,
        g_nodes: 1,
        last_rigid: if no_geometry {
            0
        } else {
            rigid_body_freedoms(geometry.kind.0)
        },
        no_geometry,
        // The unsigned test `type <= 1` (0x650583) is true only for the types 0 and 1.
        points_and_lines: matches!(geometry.kind.0, 0 | 1),
        parts: 0,
        system_points: 0,
        cached_rigid: None,
    }
}

impl<F: Application> System<F> {
    /// Return the partition of a g node: slot 28 (`idim_sys`, 0x5e0010), the owner of the list of the node.
    ///
    /// # Panics
    ///
    /// If the node is in no list of a partition. Each application node is in one.
    #[must_use]
    pub fn partition_of(&self, g: Id<GNode>) -> Id<Partition> {
        let list = self.g_nodes[g]
            .links
            .list_field()
            .expect("an application g node is in a list");
        if let Some(&set) = self.set_lists.get(&list) {
            // Slot 6 of a `DCM2_set_g_node_list` gives the partition of its set.
            return self.partition_of(set);
        }
        *self.owner.get(&list).expect("each g node list belongs to a partition")
    }

    /// Add a geometry: `DCM2_idim_sys_manager::add_g(ag, false, false)` (0x68c4b0) and the partition
    /// `add_g(ag, false)` (0x650250).
    ///
    /// The callbacks: `g_identify`, then the geometry read of `read_geometry`. A null `ag` gives the type
    /// 23 with no callback. A spline (5) or a conic (6) gives `None`: they need their own add functions.
    ///
    /// # Panics
    ///
    /// For the panics of the geometry read. The set types 7 thru 10 make a set g node: refer to `add_set_g_node` in
    /// the module `set_node`. The size type 11 makes a `DCM2_external_equal_dist`: refer to the module
    /// `external_equal`. A parametric curve (4) gets a `DCM2_parametric`: refer to the module `parametric`.
    pub fn add_g(&mut self, ag: AppPtr) -> Option<Id<GNode>> {
        let node = self.add_g_to_partition(ag, false);
        // The manager deletes the two checkers after each add, also after a null result.
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        node
    }

    /// The partition `add_g(ag, pgm)` (0x650250): the part of [`Self::add_g`] in the main partition. `pgm` is the
    /// PGM flag of slot 27 of the PGM interface.
    ///
    /// After the geometry read, a solved partition (`e_status` 1 or 2, the test at 0x650518) keeps its plan: refer
    /// to [`Self::resolve_new_g_node`]. Each other partition gets the byte +2428 = 0, thus its balance is not
    /// valid.
    ///
    /// With `pgm`, `DCM2_frustum_geometry_type` asks slot 53 of the profile manager for the type, the geometry gets
    /// the PGM frustum of [`crate::pgm::frustum::PgmBits::added`] (the end of `make_geometry_data`, 0x5e4750), and the
    /// refresh of the node gets the options 2 (`update_cache(true, true, true, 2 * pgm)`).
    ///
    /// # Panics
    ///
    /// With `pgm`: for a set type, the size type, a parametric curve, and a null profile manager, which have no port
    /// of their PGM paths.
    pub(crate) fn add_g_to_partition(&mut self, ag: AppPtr, pgm: bool) -> Option<Id<GNode>> {
        let kind = if ag.is_null() {
            GeometryKind::NOT_GEOMETRY
        } else if pgm {
            let Some(manager) = self.pgm.shared_manager() else {
                crate::pgm::not_ported("the PGM g_identify with no profile manager", 0x55_cdd0);
            };
            self.app.send_frustum_reads();
            GeometryKind(manager.pgm_g_identify(ag))
        } else {
            GeometryKind(self.app.g_identify(ag) as i32)
        };
        if matches!(kind.0, 5 | 6) {
            return None;
        }
        let p = self.main;
        if pgm
            && (SetKind::of(kind).is_some() || kind == GeometryKind::DISTANCE_SIZE || kind == GeometryKind::PARAMETRIC)
        {
            crate::pgm::not_ported(
                "the add of slot 27 of a set, a size, or a parametric curve (the PGM paths of their constructors)",
                0x65_0250,
            );
        }
        if let Some(set) = SetKind::of(kind) {
            return self.add_set_g_node(p, ag, set);
        }
        if kind == GeometryKind::DISTANCE_SIZE {
            return Some(self.add_external_equal_dist(p, ag));
        }
        let caching = self.globals.options.flag(CACHEING);
        let bonds = self.bond_lists.insert(NodeList::new());
        let mut geometry = Geometry::new(kind, ag, caching);
        if pgm && !geometry.is_not_geometry() {
            // The end of `make_geometry_data` for a geometry with a `DCM2_geometry_freedom` (slot 20 is not null):
            // `switch_to_pgm_frustum` and `set_pgm_managed(true)`.
            geometry.pgm = crate::pgm::frustum::PgmBits::added(ag);
            geometry.app = AppPtr::NULL;
            geometry.internal = true;
        }
        if kind == GeometryKind::PARAMETRIC {
            // `make_geometry_data` (0x5e4750) makes a `DCM2_parametric` (0x7728d0) for the type 4. Its cache refresh
            // asks `parametric_direction`, `parametric_limits`, and `parametric_n_discons` (measured in
            // `cb_parametric_open`).
            let relative = self.globals.resolutions.relative;
            geometry.parametric = Some(Box::new(super::parametric::ParametricGeometry::new(relative)));
        }
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        // The plain g node of the default case sets the changed flag of the deduce object (+2712, its +64).
        self.partitions[p].deduce.changed = true;
        self.update_g_cache(node, true, if pgm { 2 } else { 0 });
        if matches!(self.partitions[p].e_status, 1 | 2) {
            self.resolve_new_g_node(p, node);
        } else {
            self.partitions[p].balance_valid = false;
        }
        Some(node)
    }

    /// The branch of the partition `add_g` (0x650521 thru 0x6505c1) for a solved partition `p` (`e_status` 1 or 2).
    ///
    /// 1. Slot 194 (`DCM2_g_node::initialise`, 0x5fa9b0): [`Self::initialise_g_node`].
    /// 2. Slot 174 (`DCM2_g_node::resolve(R, U, D)`, 0x90f230) with `resolved_list` (+72), `unknown_list` (+56), and
    ///    the system dimension list (+144): [`Self::resolve_node`]. The add ignores the result.
    /// 3. If the balance is valid (byte +2428), the freedoms +2448 get `DCM2_gm_degrees_of_freedom(DCM2_geometry_base
    ///    *)` (0x5bf290, the call at 0x650562) of the geometry, and the info +2456 gets [`new_node_balance_info`] with
    ///    `operator+=` (0x300b20). That function reads the type (+24) and the table `CSWTCH_1486` with the bound 27,
    ///    as [`GeometryKind::freedoms`].
    ///
    /// Measured (`l6_oracle_position`, a free point in the main partition after a solve): `initialise` writes the
    /// internal status 1, the resolve gives 1 with the code 4, the status 11, and the sequence 1. The freedoms become
    /// 2. O(n) in the bonds of the node, as [`Self::resolve_node`].
    fn resolve_new_g_node(&mut self, p: Id<Partition>, node: Id<GNode>) {
        self.initialise_g_node(p, node);
        let unknown = self.partitions[p].unknown;
        self.resolve_node(p, node, unknown);
        if !self.partitions[p].balance_valid {
            return;
        }
        let geometry = self.geometry(node);
        let freedoms = i32::try_from(geometry.kind.freedoms()).expect("the freedoms of a type are 0 thru 6");
        let info = new_node_balance_info(geometry);
        let partition = &mut self.partitions[p];
        partition.balance_counts[0] = partition.balance_counts[0].wrapping_add(freedoms);
        partition.balance_info.add(&info);
    }

    /// `DCM2_g_node::set_creation_number` (0x5e46c0): a geometry node gets the next number of manager +36. A
    /// node that is not a geometry gets no number here. The original asks slot 310 for those types, and a variable
    /// node gets a number: refer to `set_variable_creation_number` in `system/variables.rs`.
    pub(crate) fn set_creation_number(&mut self, node: Id<GNode>) {
        if self.geometry(node).is_not_geometry() {
            return;
        }
        self.globals.geometry_counter = self.globals.geometry_counter.wrapping_add(1);
        self.geometry_mut(node).creation_number = self.globals.geometry_counter;
    }

    /// The refresh of one g node: `DCM2_g_node::update_cache(true, true, all, opts)` (0x5e41e0) for an
    /// application node with no copy. A node with offset curves reads them at the end
    /// ([`Self::update_offset_tree_cache`]).
    ///
    /// A part child refreshes its parent in its place (slot 316, a tail call). The cache status becomes 2, then the
    /// geometry read runs. Then the node data refresh (slot 39): a spline refreshes its control points
    /// ([`Self::update_spline_cache`]), and the other node data of the port have no refresh. With `all` and the bit 2
    /// of `opts`, the resolving bias of a free geometry asks the application (`g_transform_bias`). Slot 320
    /// (`cache_geometry_position`) gives a node with no entry an entry of the PGM positions caches, if they exist.
    /// Then slot 176
    /// of the geometry of each part child runs, which is empty for the plain geometry (0x5b0620): refer to
    /// [`Geometry::frustum_reads`].
    ///
    /// The port has one cache optimiser for the partition of the refresh. The original asks the optimiser of the
    /// partition of the node (`can_update` 0x63b2e0 with slot 6 of the list +8 of the node), and it writes the cache
    /// status of that partition. For a part child, the node is the parent, thus the default strategy of a different
    /// partition updates it at each call. The port gives the same callbacks: in the manager refresh, the flagged
    /// parents (`DCM2_flagged_nodes`) give each parent one refresh in a call. Without them, a second node with the
    /// creation number of the parent in the same partition is necessary, but `undo_splits` keeps a maximum of one
    /// child of a parent in each partition. The cache status 2 goes to the partition of the node that reads
    /// ([`Self::update_node_cache_status`]).
    pub(crate) fn update_g_cache(&mut self, node: Id<GNode>, all: bool, opts: u32) {
        self.update_g_cache_tree(node, true, all, opts);
    }

    /// `DCM2_g_node::update_cache(read_tree, true, all, opts)` (0x5e41e0): [`Self::update_g_cache`], whose first
    /// argument is `read_tree`. O(n) in the offset tree.
    ///
    /// With `read_tree` false, `update_cache_for_tree(all, false, true, opts)` (0x5e3fd0) gives each offset and copy
    /// of the tree slot 200 of its geometry (`update_bounds`), which reads no callback and has no state in the port,
    /// in place of the read of [`Self::update_offset_tree_cache`].
    pub(crate) fn update_g_cache_tree(&mut self, node: Id<GNode>, read_tree: bool, all: bool, opts: u32) {
        if self.g_nodes[node].pattern.is_some() {
            // Slot 45 of a pattern node is its own function (0x79dc60, 0x79f130).
            self.update_pattern_cache(node, all);
            return;
        }
        if self.g_nodes[node].pattern_2d.is_some() {
            // Slot 45 of a 2D pattern node is its own function (0x7a6060).
            self.update_pattern_2d_cache(node, all);
            return;
        }
        if self.g_nodes[node].public_variable.is_some() {
            // `DCM2_variable_g_node::update_cache` (slot 45, 0xb7f790): the base function does nothing for the type
            // bits 0xA703800, then the resolving bias (0x5f5f20) with slot 298 (`v_transform_bias`, 0xb7f390), then
            // the angle start value (0xb7b790).
            if all && opts & 2 == 2 {
                self.update_resolving_bias(node);
            }
            self.update_angle_start_value(node);
            return;
        }
        if self.is_external_equal_dist(node) {
            self.update_external_equal_dist_cache(node);
            return;
        }
        if self.geometry(node).is_not_geometry() {
            return;
        }
        if let Some(parent) = self.g_nodes[node].part_parent {
            self.update_g_cache_tree(parent, read_tree, all, opts);
            return;
        }
        // `can_update` (0x63b2e0): the optimal strategy of the cache optimiser updates each creation number once.
        let creation_number = self.geometry(node).creation_number;
        if let Some(seen) = &mut self.cache_optimiser
            && !seen.insert(creation_number)
        {
            return;
        }
        self.update_node_cache_status(node, 2);
        self.read_geometry(node, all);
        // The node data refresh (slot 39): the spline node data and the conic node data have one in the port.
        if self.geometry(node).spline.is_some() {
            self.update_spline_cache(node, all, opts);
        }
        if self.geometry(node).conic.is_some() {
            self.update_conic_cache(node, all, opts);
        }
        if all && opts & 2 == 2 {
            self.update_resolving_bias(node);
        }
        // Slot 320 (`cache_geometry_position`, 0x823500) with the geometry positions cache of the PGM (manager globals
        // +352): a node with no entry gets one while the caches exist, for example a node of slot 27 after slot 51.
        if let Some(mut caches) = self.pgm.positions.take() {
            self.cache_geometry_position(node, &mut caches);
            self.pgm.positions = Some(caches);
        }
        if read_tree && (!self.g_nodes[node].offsets.is_empty() || !self.g_nodes[node].copies.is_empty()) {
            self.update_offset_tree_cache(node, all, opts);
        }
    }

    /// `DCM2_idimension_system::update_cache_status(P, s)` (0x63a870): the cache status (g2 globals +108) becomes
    /// `s`, unless it is `s` or the change is from 1 to 2.
    pub(crate) fn update_cache_status(&mut self, s: i32) {
        let old = self.globals.cache_status;
        if s == old || (s == 2 && old == 1) {
            return;
        }
        self.globals.cache_status = s;
    }

    /// `DCM2_idimension_system::update_cache_status(s)` (0x63a870) on the partition of `node`, as
    /// `DCM2_g_node::update_cache` (slot 45) calls it with slot 28 (`idim_sys`) of the node. O(1).
    ///
    /// The refresh of a partition reads the part parent of a part child. The parent can be in a different partition,
    /// and then the cache status of that partition changes, not the status of the partition of the refresh. Measured
    /// with `gdb` in the CAD model of the seed 23807: the refresh in `DCM_check_type` reads the fixed line of a
    /// different partition through its child, and that partition stays at the status 2 until the next refresh. Thus
    /// `DCM_underdefined_dof` sends the debug message of `update_cache_for_non_fully_updated` (0x69a6b0).
    pub(crate) fn update_node_cache_status(&mut self, node: Id<GNode>, s: i32) {
        let list = self.g_nodes[node].links.list_field();
        let p = list.and_then(|list| match self.set_lists.get(&list) {
            Some(&set) => Some(self.partition_of(set)),
            None => self.owner.get(&list).copied(),
        });
        self.update_partition_cache_status(p, s);
    }

    /// `DCM2_idimension_system::update_cache_status(s)` (0x63a870) on the partition `p`: the saved g2 globals of a
    /// partition that is not active, else the active globals ([`Self::update_cache_status`]). `None` and an erased
    /// partition also give the active globals. O(1).
    pub(crate) fn update_partition_cache_status(&mut self, p: Option<Id<Partition>>, s: i32) {
        match p {
            Some(p) if p != self.g2_owner && self.partitions.get(p).is_some() => {
                let resolutions = self.globals.resolutions;
                let g2 = self.partitions[p]
                    .g2
                    .get_or_insert_with(|| super::g2::G2Globals::new(&resolutions));
                if !(s == g2.cache_status || (s == 2 && g2.cache_status == 1)) {
                    g2.cache_status = s;
                }
            }
            _ => self.update_cache_status(s),
        }
    }

    /// The geometry read: slot 175 of the geometry (`update_cached_value`). Only an application geometry with a
    /// cache reads (the frustum gate of 110.5: +32 bit 0 is set for a geometry that is not internal).
    ///
    /// - A point (0x5b8040): `point_point`.
    /// - A line (0x5bd690): `line_point`, then `line_direction`, normalised with [`Vec2::normalised`] because
    ///   manager globals byte +26 is 0.
    /// - A circle (0x5b88f0): `circle_center`, then `circle_radius`. With `all`, the bits 1 to 3 of +372 clear
    ///   first, also for an internal circle.
    /// - An ellipse (0x43f120): refer to [`Self::read_ellipse`].
    ///
    /// The answers of the callbacks before `D3U_normalise` go into [`Geometry::answers`].
    ///
    /// Slot 175 of a `DCM2_copy_geometry` (the geometry of a split child) is `DCM2_geometry::update_cached_value`
    /// (0x5b0630, the relocation at 0xdaab70), which has no body.
    pub(crate) fn read_geometry(&mut self, node: Id<GNode>, all: bool) {
        let geometry = self.geometry_mut(node);
        if geometry.original.is_some() {
            return;
        }
        if all && matches!(geometry.cached, Some(GeometryValue::Circle { .. })) {
            geometry.flags_372 &= 0xFFFF_FFF1;
        }
        if geometry.copy_parametric.is_some() {
            // Slot 175 of the copy of a curve is its own function (0x5d39e0), also for an internal copy.
            self.update_copy_cache(node, all);
            return;
        }
        if geometry.internal {
            if geometry.reads_pgm_frustum() {
                self.read_pgm_geometry(node);
            }
            return;
        }
        if geometry.offset.is_some() {
            // Slot 175 of an offset curve is its own function (0x5d8020).
            self.read_offset(node);
            return;
        }
        if geometry.relative_transform.is_some() {
            // Slot 175 of a relative transform is its own function (0x94a2b0).
            self.read_relative_transform(node);
            return;
        }
        if geometry.type_bit & 0x0400_0380 != 0 {
            // Slot 175 of a set geometry: only a uni- or a bi-scalable set with a cache reads its direction.
            self.read_set_direction(node);
            return;
        }
        let ag = geometry.app;
        let (answers, value) = match geometry.cached {
            Some(GeometryValue::Point { .. }) => {
                let value = GeometryValue::Point {
                    position: vec(self.app.point_point(ag)),
                };
                (value, value)
            }
            Some(GeometryValue::Line { .. }) => {
                let point = vec(self.app.line_point(ag));
                let direction = vec(self.app.line_direction(ag));
                let normalised = direction.normalised();
                (
                    GeometryValue::Line { point, direction },
                    GeometryValue::Line {
                        point,
                        direction: normalised,
                    },
                )
            }
            Some(GeometryValue::Circle { .. }) => {
                let centre = vec(self.app.circle_center(ag));
                let radius = self.app.circle_radius(ag);
                let value = GeometryValue::Circle { centre, radius };
                (value, value)
            }
            // The cache of a geometry never holds a pattern: the pattern data is in `Geometry::pattern`.
            Some(GeometryValue::Pattern { .. } | GeometryValue::Pattern2d { .. }) => {
                unreachable!("a cached pattern value (task B.4)")
            }
            Some(GeometryValue::Ellipse { .. }) => self.read_ellipse(ag),
            // `DCM2_spline::update_cached_value` (0x5dbde0) calls no callback (refer to `super::spline`).
            // `DCM2_conic::update_cached_value` (0x3056a0) has no body (refer to `super::conic`).
            Some(GeometryValue::Spline | GeometryValue::Conic) | None => return,
            // `DCM2_parametric::update_cached_value(all)` (0x771ea0), refer to `super::parametric`.
            Some(GeometryValue::Parametric) => {
                self.update_parametric_cache(node, all);
                return;
            }
            Some(GeometryValue::RelativeTransform { .. }) => {
                panic!("a cached value of a relative transform (0x94a2b0) comes with task B.4")
            }
        };
        let geometry = self.geometry_mut(node);
        geometry.cached = Some(value);
        geometry.answers = Some(answers);
    }

    /// `DCM2_g_node::should_update_resolving_bias` (0x5f5e30): `false` for a system node (slot 55) and a fixed node
    /// (+140 is 0). For a geometry with a type bit of 0xF047F or the type 26, the inverse of
    /// `DCM2_geometry_freedom::internal` ([`Geometry::internal_word`]). For the other types, only a variable node
    /// (slot 310) with the same test on its geometry. O(1).
    pub(crate) fn should_update_resolving_bias(&self, node: Id<GNode>) -> bool {
        /// The type bits of `should_update_resolving_bias` that test the geometry itself.
        const OWN_TYPE_BITS: u32 = 0x000F_047F;
        let g = &self.g_nodes[node];
        let geometry = &self.geometries[g.geometry];
        let own = geometry.type_bit & OWN_TYPE_BITS != 0 || geometry.kind.0 == 26;
        g.fixed != FixedState::FIXED
            && !self.system_node(node)
            && (own || self.is_variable_g(node))
            && !geometry.internal_word()
    }

    /// `DCM2_resolving_bias::update_cache` (0x8fc1f0): the bias record {kind, weight} of a node (g node +520).
    ///
    /// A fixed node, and a node for which `should_update_resolving_bias` (0x5f5e30) is false, get {1, 0.0} if
    /// they have a record. Else the callback `g_transform_bias` (through slot 298 and the wrapper 0x55dfb0)
    /// decides: the answer 1 gives {0, w} and the answer 2 gives {2, w}, with a new record if necessary. Other
    /// answers give {1, w} only to an existing record.
    ///
    /// `should_update_resolving_bias` (0x5f5e30) is false for a system node (slot 55). For a geometry with a type bit
    /// of 0xF047F or the type 26, it is the inverse of the internal flag of the geometry. For the other types (for
    /// example a set), it asks `variable_g` (slot 310): only a variable node can get an update, with the internal flag
    /// of its geometry. Thus a set gets no callback. Measured with `gdb` in the api seed 3196: the cache update of a
    /// scalable set and its three points calls `g_transform_bias` for the three points only.
    pub(crate) fn update_resolving_bias(&mut self, node: Id<GNode>) {
        let g = &self.g_nodes[node];
        if g.fixed == FixedState::FIXED || !self.should_update_resolving_bias(node) {
            if let Some(record) = &mut self.g_nodes[node].bias {
                *record = (1, 0.0);
            }
            return;
        }
        let ag = self.geometries[g.geometry].app;
        // Slot 298 of a public variable is `DCM2_variable_g_node::enquire_transform_bias_data_from_frustum` (0xb7f390):
        // the callback `v_transform_bias` (measured in the journal of `j7_comsol_variable_journal`). The wrapper of a
        // geometry (0x55dfb0 with the flag false) asks the application only with an application pointer (+40): a
        // geometry of the PGM interface has none before slot 30 (`set_application_pointer_g`), and then the answer is
        // 0 with the weight 0.
        let (kind, weight): (ffi::DCM_transform_bias, f64) = if g.public_variable.is_some() {
            self.app.v_transform_bias(ag)
        } else if ag.is_null() {
            (ffi::DCM_transform_bias(0), 0.0)
        } else {
            self.app.g_transform_bias(ag)
        };
        let record = &mut self.g_nodes[node].bias;
        match kind.0 {
            1 => *record = Some((0, weight)),
            2 => *record = Some((2, weight)),
            _ => {
                if let Some(r) = record {
                    *r = (1, weight);
                }
            }
        }
    }

    /// `DCM2_g_node::dcm_status` (slot 97, 0x5ede10): the public status of a g node.
    ///
    /// Frozen gives 2 (`G_FROZEN`), and free gives the map of the internal status. Fixed gives the same map if an r
    /// node of the radius bonds fixes the node (slot 155), else 1 (`G_FIXED`). The lock chain of the owner list (slot
    /// 10) is null for a partition list.
    #[must_use]
    pub fn dcm_status(&self, node: Id<GNode>) -> i32 {
        let g = &self.g_nodes[node];
        let mapped = || g_node_status_of(g.s_status[status_slot(self.globals.apply_state.0)]);
        match g.fixed {
            FixedState::FROZEN => 2,
            FixedState::FREE => mapped(),
            FixedState::FIXED if self.fixing_by_lock(node) => mapped(),
            FixedState::FIXED => 1,
            _ => 0,
        }
    }

    /// `DCM2_g_node::fixing_by_lock(true)` (0x5e5670): `true` if an r node of the radius bonds (g node +176) fixes
    /// the node (slot 155, `fixing`). Each caller of the original gives `true`, thus without such an r node the search
    /// continues on the owner of the list of the node (the slots 10 and 7 of the list +8): the set of a member
    /// ([`Self::my_set`]). The owner list of a partition has no owner, thus the search stops there. O(n) radius bonds.
    #[must_use]
    pub fn fixing_by_lock(&self, node: Id<GNode>) -> bool {
        let mut g = node;
        loop {
            let fixing = self.g_nodes[g].radius_bonds.is_some_and(|list| {
                nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                    .into_iter()
                    .any(|h| self.r_nodes[self.radius_bonds[h].r_node].fixing())
            });
            if fixing {
                return true;
            }
            match self.my_set(g) {
                Some(set) => g = set,
                None => return false,
            }
        }
    }

    /// `DCM2_g_node::set_status(st, false)` (slot 29, 0x930f20): write the internal status into the slot of the
    /// apply-transforms state.
    pub(crate) fn set_g_status(&mut self, node: Id<GNode>, status: i32) {
        let k = status_slot(self.globals.apply_state.0);
        self.g_nodes[node].s_status[k] = status;
    }

    /// `DCM2_gm_change_status(old, new, freedom)` (0x5c2160): the callback `g_status` on a change of the public
    /// status, for a geometry with an application pointer. The wrapper 0x55ffc0 converts the two values for the
    /// status version.
    pub(crate) fn change_status(&self, old: i32, new: i32, ag: AppPtr) {
        if old == new || ag.is_null() {
            return;
        }
        let version = self.globals.options.get(keys::VERSION_NUMBER);
        let status = |v: i32| {
            let v = convert_not_consistent(version, v);
            GNodeStatus::try_from(ffi::g_node_status(v)).expect("the status maps give the values 0 to 11 only")
        };
        self.app.g_status(status(old), status(new), ag);
    }

    /// `DCM2_gm_change_underdef_status(old, new, freedom)` (0x5c21c0): the test compares the raw values, and the
    /// callback `new_underdefined_status` gets the values of [`convert_to_ext_status`].
    pub(crate) fn change_underdefined_status(&self, old: i32, new: i32, ag: AppPtr) {
        if old == new || ag.is_null() {
            return;
        }
        self.app
            .new_underdefined_status(convert_to_ext_status(old), convert_to_ext_status(new), ag);
    }

    /// Fix or release a geometry: `DCM2_idim_sys_manager::fix(g)` (0x692e70), the partition `fix` (0x641350),
    /// and `DCM2_g_node::fix` (0x5f74f0).
    ///
    /// A fixed node becomes free and a free node becomes fixed. The release of a fixed node puts its partition
    /// on the repartition stack. The partition always resets first. Then the node sends `g_status` and
    /// `new_underdefined_status` on a change.
    pub fn fix(&mut self, node: Id<GNode>) {
        let kind = self.geometry(node).kind.0;
        if matches!(kind, 16 | 17 | 25) {
            return;
        }
        let p = self.partition_of(node);
        if self.g_nodes[node].fixed == FixedState::FIXED {
            self.set_requires_partitioning(p);
        }
        self.reset(p, true);
        if self.g_nodes[node].t_node.is_some() {
            // Slot 86 of a t node: `DCM2_t_node::fix` (0xb036d0). `DCM_fix_p` of a parameter node that is a t node
            // comes here (`dimension_system::fix(p_node *)`, 0x3a6140, with the manager globals byte +16).
            self.fix_t_node(node);
        } else {
            self.fix_node(node);
        }
        // The manager fix (0x692e70) deletes the two checkers after the fix.
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
    }

    /// `set_requires_partitioning(P)`: push P on the repartition stack, unless P is the main partition or is on
    /// the stack.
    pub(crate) fn set_requires_partitioning(&mut self, p: Id<Partition>) {
        if p != self.main && !self.repartition.contains(&p) {
            self.repartition.push(p);
        }
    }

    /// `DCM2_g_node::fix()` (0x5f74f0) for an application node (the long path).
    pub(crate) fn fix_node(&mut self, node: Id<GNode>) {
        let before = self.dcm_status(node);
        let g = &mut self.g_nodes[node];
        g.previous_status[1] = before;
        g.previous_underdefined[1] = g.underdefined;
        let release = g.fixed == FixedState::FIXED;
        // `now_fixed` changes only the deduce tables (task B.6).
        let state = if release { FixedState::FREE } else { FixedState::FIXED };
        g.fixed = state;
        self.update_unmovable_status_for(node, state);
        if release {
            self.set_g_status(node, UNKNOWN);
        }
        let after = self.dcm_status(node);
        let g = &mut self.g_nodes[node];
        g.underdefined = 0;
        g.status = after;
        let (old_status, new_status) = (g.previous_status[1], g.status);
        let (old_under, new_under) = (g.previous_underdefined[1], g.underdefined);
        let ag = self.geometries[g.geometry].app;
        self.change_status(old_status, new_status, ag);
        self.change_underdefined_status(old_under, new_under, ag);
        let g = &mut self.g_nodes[node];
        g.previous_status[1] = g.status;
        g.previous_underdefined[1] = g.underdefined;
    }

    /// The partition reset `DCM2_idimension_system::reset(P, a3)`: the clone 0x640e30, thus [`System::reset`]. A
    /// solved partition (`e_status` not 0) gets `clean_up_nodes` first. O(n) in the nodes.
    pub(crate) fn reset_partition(&mut self, p: Id<Partition>, a3: bool) {
        self.reset(p, a3);
    }
}

/// Make a vector of a callback answer.
fn vec(v: [f64; 2]) -> Vec2 {
    Vec2::new(v[0], v[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    fn system(shapes: &[(usize, Shape)]) -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        app.dimensions.insert(99, (DType::Distance, 1.0));
        System::new(app, 1.0e-8, 1000.0)
    }

    #[test]
    fn convert_to_ext_status_gives_the_test_vectors_of_the_notes() {
        for (v, ext) in [(-1, 0), (0, 0), (16, 16), (0x80_0001, 1), (0x7FFF_FFFF, 0x7F_FFFF)] {
            assert_eq!(convert_to_ext_status(v), ext, "{v:#x}");
        }
    }

    #[test]
    fn add_g_reads_each_class_in_the_order_of_the_original() {
        let mut s = system(&[
            (1, Shape::Point([3.0, 4.0])),
            (2, Shape::Line([1.0, 1.0], [0.0, 2.0])),
            (3, Shape::Circle([5.0, 5.0], 1.5)),
        ]);
        let ids: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        assert_eq!(
            s.app.take_log(),
            [
                "g_identify(1)",
                "point_point(1)",
                "g_identify(2)",
                "line_point(2)",
                "line_direction(2)",
                "g_identify(3)",
                "circle_center(3)",
                "circle_radius(3)"
            ]
        );
        assert_eq!(
            s.geometry(ids[1]).cached,
            Some(GeometryValue::Line {
                point: Vec2::new(1.0, 1.0),
                direction: Vec2::new(0.0, 1.0)
            })
        );
        // The creation numbers start at 1, and the list holds the last node first.
        let numbers: Vec<i32> = ids.iter().map(|&g| s.geometry(g).creation_number).collect();
        assert_eq!(numbers, [1, 2, 3]);
        let unknown = s.partitions[s.main].unknown;
        assert_eq!(
            crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, unknown),
            [ids[2], ids[1], ids[0]]
        );
        assert_eq!(s.globals.cache_status, 2);
    }

    #[test]
    fn the_full_circle_refresh_clears_the_cached_inversion_answer() {
        let mut s = system(&[(3, Shape::Circle([5.0, 5.0], 1.5))]);
        let c = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        s.geometry_mut(c).flags_372 = 0x1F;
        s.update_g_cache(c, false, 0);
        assert_eq!(s.geometry(c).flags_372, 0x1F);
        s.update_g_cache(c, true, 0);
        assert_eq!(s.geometry(c).flags_372, 0x11);
    }

    #[test]
    fn a_fixed_node_with_a_plain_radius_node_stays_fixed() {
        let mut s = system(&[(3, Shape::Circle([5.0, 5.0], 1.5))]);
        s.app.dimensions.insert(10, (DType::Radius, 2.0));
        let c = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        s.fix(c);
        assert!(!s.fixing_by_lock(c));
        assert_eq!(s.dcm_status(c), 1);
    }

    #[test]
    fn a_null_application_pointer_gives_a_node_with_no_callback() {
        let mut s = system(&[]);
        let g = s.add_g(AppPtr::NULL).expect("type 23 makes a node");
        assert_eq!(s.geometry(g).kind, GeometryKind::NOT_GEOMETRY);
        assert_eq!(s.geometry(g).creation_number, 0);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_balance_info_of_a_new_node_gives_the_measured_values() {
        let point = Geometry::new(GeometryKind(0), AppPtr::from_addr(1), true);
        let info = new_node_balance_info(&point);
        assert_eq!((info.classes, info.g_nodes, info.last_rigid), (1, 1, 2));
        assert!(!info.no_geometry && info.points_and_lines);
        assert_eq!((info.constraints, info.rows, info.parts), (0, 0, 0));
        let circle = Geometry::new(GeometryKind(2), AppPtr::from_addr(2), true);
        let info = new_node_balance_info(&circle);
        assert_eq!(info.last_rigid, rigid_body_freedoms(2));
        assert!(!info.points_and_lines);
        let none = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, true);
        let info = new_node_balance_info(&none);
        assert_eq!(info.last_rigid, 0);
        assert!(info.no_geometry);
    }

    #[test]
    fn an_add_after_a_solve_resolves_the_new_point_at_once() {
        let mut s = system(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 4.0])),
            (3, Shape::Point([0.3, -0.2])),
        ]);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.add_d(AppPtr::from_addr(99), g1, g2).expect("a distance");
        s.fix(g1);
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let main = s.main;
        assert_eq!(
            s.partitions[main].e_status, 1,
            "tidy_up writes 1 for the main partition"
        );
        let before = s.partitions[main].balance_counts[0];
        let counter = s.partitions[main].plan_counter;
        s.app.take_log();
        let g3 = s.add_g(AppPtr::from_addr(3)).expect("a point");
        assert_eq!(s.app.take_log(), ["g_identify(3)", "point_point(3)"]);
        // Measured (`l6_oracle_position`): the code 4, the status 11 in the slot of the state, and the next sequence.
        let resolved = s.partitions[main].resolved;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, resolved), [g3]);
        assert_eq!(s.g_nodes[g3].resolvable_type, 4);
        assert_eq!(s.g_nodes[g3].s_status, [11, 1, 1]);
        assert_eq!(s.g_nodes[g3].sequence, counter);
        assert_eq!((s.status_g(g3), s.dcm_status(g3)), (0, 10));
        // Measured with `gdb` after the resolve (0x65054a): the s index 0.0 with the case 2, the heap key 0.0, the root
        // 0, the flag words +488 and +492 = 0, and the depth −1.
        let n = &s.g_nodes[g3];
        assert_eq!((n.s_index.to_bits(), n.s_index_case.0, n.heap_key.to_bits()), (0, 2, 0));
        assert_eq!((n.root_number, n.flags, n.flags_492, n.depth), (0, 0, 0, -1));
        // Measured: the balance of the main partition stays valid, and its freedoms get the 2 of the point.
        assert!(s.partitions[main].balance_valid);
        assert_eq!(s.partitions[main].balance_counts[0], before + 2);
        assert_eq!(s.partitions[main].balance_info.g_nodes, 1);
        // The fix after the add sends the status of the resolve as the old status (measured: `g_status(10, 1)`).
        s.fix(g3);
        assert_eq!(
            s.app.take_log(),
            ["g_status(10, 1, 3)", "new_underdefined_status(0, 0, 3)"]
        );
    }

    #[test]
    fn adds_in_a_row_after_a_solve_get_the_next_sequences_and_sum_their_balance() {
        let mut s = system(&[
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 4.0])),
            (3, Shape::Point([5.0, 1.0])),
            (4, Shape::Line([5.0, 1.0], [0.0, 1.0])),
            (5, Shape::Circle([6.0, 0.5], 1.5)),
        ]);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.add_d(AppPtr::from_addr(99), g1, g2).expect("a distance");
        s.fix(g1);
        s.re_evaluate(true, dcm_types::enums::SolvingMode::StandardSolve);
        let main = s.main;
        let (before, counter) = (s.partitions[main].balance_counts[0], s.partitions[main].plan_counter);
        let new: Vec<_> = (3..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        // Measured (`l6_grow_segment` and `l6_add_circle_line`): each node gets the code 4, the status 11, and the next
        // sequence. The freedoms add 2, 2, and 3. The info adds the classes, the g nodes, and the rigid freedoms 2.
        for (i, &g) in new.iter().enumerate() {
            assert_eq!(s.g_nodes[g].resolvable_type, 4);
            assert_eq!(s.g_nodes[g].s_status[0], 11);
            assert_eq!(
                s.g_nodes[g].sequence,
                counter + i32::try_from(i).expect("a small index")
            );
        }
        let resolved = s.partitions[main].resolved;
        assert_eq!(nodes_of(&s.g_nodes, &s.g_lists, resolved), [new[2], new[1], new[0]]);
        let q = &s.partitions[main];
        assert_eq!(q.balance_counts[0], before + 7);
        let info = q.balance_info;
        assert_eq!((info.classes, info.g_nodes, info.last_rigid), (3, 3, 6));
        assert!(!info.no_geometry && !info.points_and_lines);
    }

    #[test]
    fn an_add_before_a_solve_makes_the_balance_not_valid() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0]))]);
        s.partitions[s.main].balance_valid = true;
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        assert!(!s.partitions[s.main].balance_valid);
        assert_eq!(s.g_nodes[g].s_status, [16; 3]);
    }

    #[test]
    fn fix_sends_the_measured_arguments() {
        let mut s = system(&[(1, Shape::Point([0.0, 0.0]))]);
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        s.app.take_log();
        s.fix(g);
        // Measured (notes 110.6): G_UNKNOWN to G_FIXED, and the raw −1 to 0 gives the converted (0, 0).
        assert_eq!(
            s.app.take_log(),
            ["g_status(0, 1, 1)", "new_underdefined_status(0, 0, 1)"]
        );
        // A second fix releases the node: G_FIXED to G_UNKNOWN, and the raw values 0 and 0 send nothing more.
        s.fix(g);
        assert_eq!(s.app.take_log(), ["g_status(1, 0, 1)"]);
        assert_eq!(s.g_nodes[g].fixed, FixedState::FREE);
        // The release of a fixed node in the main partition does not push the main partition.
        assert!(s.repartition.is_empty());
        assert_eq!(s.partitions[s.main].changed_status, 4);
    }
}
