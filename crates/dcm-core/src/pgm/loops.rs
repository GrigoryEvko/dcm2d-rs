//! The high-level PGM d nodes: the loop dimensions of the profile manager (`DCM2_high_level_pgm_d_node`,
//! `DCM2_pgm_loop_d_node`, and its three classes for the length, the area, and the centroid).
//!
//! The slots 13, 14, and 15 of the interface add a node (`DCM2_idimension_system::add_pgm_loop_length_d` 0x829d00,
//! `add_pgm_loop_area_d` 0x829e20, and `add_pgm_loop_centroid_d` 0x82a1e0). Slot 18 (`update_loop_d_gnodes`,
//! 0x82a350) gives the edges of the loop.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::{Pgm, not_ported};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};

/// The option 1000580: the adds of the interface give a label to the new node (`DCM2_idim_sys_manager::set_label`).
const OPTION_LABEL: i32 = 1_000_580;

/// The option 10430 (`INCREMENTAL_RIGID_DIMENSION_UPDATE`): the refresh reads the value of a rigid node too.
const OPTION_INCREMENTAL_RIGID: i32 = 10_430;

/// The kind of a high-level PGM d node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum LoopKind {
    /// The length of the loop (`DCM2_pgm_loop_length_d_node`, the type word 68)
    Length,
    /// The area of the loop (`DCM2_pgm_loop_area_d_node`, the type word 69)
    Area,
    /// The centroid of the loop at a point (`DCM2_pgm_loop_centroid_d_node`, the type word 70, the point at +408)
    Centroid(Id<GNode>),
}

impl LoopKind {
    /// Return the type word +236 of the node: the answer of `d_identify` (slot 131).
    #[must_use]
    pub const fn type_word(self) -> i32 {
        match self {
            Self::Length => 68,
            Self::Area => 69,
            Self::Centroid(_) => 70,
        }
    }
}

/// One edge of a loop: `DCM2_pgm_edge` (0x78 bytes). The links +56 (the next edge) and +64 (the edge before) are the
/// sequence of [`HighLevelD::edges`], and a closed loop links the last edge to the first.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Edge {
    /// The sense of the coedge (+8)
    pub sense: bool,
    /// The start point (+16), or `None`
    pub start: Option<Id<GNode>>,
    /// The end point (+24), or `None`
    pub end: Option<Id<GNode>>,
    /// The curve (+32), or `None`
    pub curve: Option<Id<GNode>>,
    /// The active coincidence between the curve and the start point (+40)
    pub start_coincidence: Option<Id<DNode>>,
    /// The active coincidence between the curve and the end point (+48)
    pub end_coincidence: Option<Id<DNode>>,
}

/// A high-level PGM d node.
#[derive(Clone, Debug)]
pub struct HighLevelD {
    /// The kind
    pub kind: LoopKind,
    /// The application pointer (+312)
    pub app: AppPtr,
    /// The frustum pointer (+320): the answer of slot 98 of the profile manager
    pub frustum: AppPtr,
    /// The value (+336): the frustum function `dimension_value` of the frustum pointer. A centroid has none
    pub value: f64,
    /// The byte +344: the second argument of the constructor (0x80e080). The three adds give `false`
    pub flag_344: bool,
    /// The rigidity bit (v node +232 bit 0): `set_rigidity` (slot 12 of the interface). The constructor writes 0
    pub rigid: bool,
    /// The public status (`DCM2_v_node` +216), a `d_node_status`. The constructor writes 0, and the port has no
    /// writer
    pub status: i32,
    /// The two previous public statuses (+220, +224). `output_status` (0x80de10) reads +224
    pub previous_status: [i32; 2],
    /// The internal statuses of the three apply-state slots (`DCM2_s_node` +72, +76, +80), a `DCM2_node_status`. The
    /// constructor writes 16 into each slot. `gdb` measured the PGM model of the seed 4: the writers are
    /// `DCM2_v_node::initialise` (refer to [`System::initialise_high_level_nodes`]),
    /// `set_status_slots_from_current`, and the restore of the temporary nodes info cache (slot 110)
    pub s_status: [i32; 3],
    /// The two stored internal statuses (`DCM2_s_node` +84, +88)
    pub stored_status: [i32; 2],
    /// The loop is closed (+392): the first flag of slot 18
    pub closed: bool,
    /// The byte +393: the second flag of slot 18
    pub flag_393: bool,
    /// The byte +394: the third flag of slot 18
    pub flag_394: bool,
    /// The edges (the array +352), in sequence
    pub edges: Vec<Edge>,
    /// The coedges of the application (the array +368), one for each edge
    pub coedges: Vec<AppPtr>,
    /// The hub g node (+384): `construct` (0x82b230) makes it, and the erase of the hub (0x83a160) writes null. Refer
    /// to [`super::hub`]
    pub hub: Option<Id<GNode>>,
    /// The variable g node of a variable dimension (+400): `make_variable_dimension` (0x82a840) makes it. The port has
    /// no writer (slot 134 of the interface, `variable_dimension`, has no port), thus it stays `None`
    pub variable: Option<Id<GNode>>,
}

impl HighLevelD {
    /// The constructor `DCM2_high_level_pgm_d_node(app, false, list, ...)` (0x80e080) and the constructor of the loop
    /// class: no edges, the flags +392 thru +394 are 0, and no hub.
    fn new(kind: LoopKind, app: AppPtr, frustum: AppPtr) -> Self {
        Self {
            kind,
            app,
            frustum,
            value: 0.0,
            flag_344: false,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            s_status: [16; 3],
            stored_status: [16; 2],
            closed: false,
            flag_393: false,
            flag_394: false,
            edges: Vec::new(),
            coedges: Vec::new(),
            hub: None,
            variable: None,
        }
    }
}

/// The edges of slot 18 of the interface (`update_loop_d_gnodes`), one entry of each array for each edge.
#[derive(Clone, Copy, Debug)]
pub struct EdgeInput<'a> {
    /// The senses of the coedges
    pub senses: &'a [bool],
    /// The start points: `None` for a null entry
    pub starts: &'a [Option<Id<GNode>>],
    /// The end points
    pub ends: &'a [Option<Id<GNode>>],
    /// The curves
    pub curves: &'a [Option<Id<GNode>>],
    /// The coedges of the application
    pub coedges: &'a [AppPtr],
}

impl Pgm {
    /// Return the node `h`.
    ///
    /// # Panics
    ///
    /// If the node is not in the arena.
    #[must_use]
    pub fn node(&self, h: Id<HighLevelD>) -> &HighLevelD {
        &self.nodes[h]
    }
}

impl<F: Application> System<F> {
    /// The adds of the slots 13, 14, and 15 of the interface (`DCM2_profile_itf_impl::add_loop_length_d` 0x814580,
    /// `add_loop_area_d` 0x814630, and `add_loop_centroid_d` 0x8146e0). O(n) in the nodes of the main partition (the
    /// reset).
    ///
    /// `DCM2_idim_sys_manager::add_pgm_loop_*_d` (0x68f140) asks the slot `allowed_to_add_v` of the manager (the base
    /// function, thus always), and calls the add of the main partition: the reset `reset(false, false, true, false)`
    /// (0x641bd0), the constructor of the node with the frustum pointer of slot 98 of the profile manager, the head of
    /// the high-level list, the next s node handle (`DCM2_io_handled`, refer to `take_handle`), and
    /// `update_cache_for_PGM(true)` (0x80e160): the value from the frustum function
    /// `dimension_value` of the frustum pointer, except for a centroid. Then the manager deletes its two checkers.
    ///
    /// # Panics
    ///
    /// With no profile manager (the original reads a null pointer), and with the option 1000580 (the label of the add,
    /// `DCM2_idim_sys_manager::set_label`).
    pub fn add_pgm_loop_d(&mut self, app: AppPtr, kind: LoopKind) -> Id<HighLevelD> {
        let main = self.main;
        self.reset_with(main, false, false, true, false);
        let frustum = match self.pgm.manager() {
            Some(manager) => manager.frustum_pointer(app),
            None => not_ported(
                "a high-level PGM d node with no profile manager (the constructor reads a null pointer)",
                0x80_e080,
            ),
        };
        let mut node = HighLevelD::new(kind, app, frustum);
        if !matches!(kind, LoopKind::Centroid(_)) {
            node.value = self.app.dimension_value(frustum);
        }
        let h = self.pgm.nodes.insert(node);
        // The constructor of `DCM2_d_node` (0x405980) is an s node constructor (0x9d6c40): the node takes the next
        // handle. Measured in the `pgm` seed 1779: with no handle of the loop nodes, the NODE_HANDLE of the equation
        // of slot 21 in a later transmit section was 7 less than in the original, for the 7 adds of loops before it.
        self.take_handle(crate::system::delete::l_handle(h));
        self.pgm.order.insert(0, h);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        if self.globals.options.get(OPTION_LABEL) != 0 {
            not_ported(
                "the label of a high-level PGM d node with the option 1000580 (DCM2_idim_sys_manager::set_label)",
                0x81_4580,
            );
        }
        h
    }

    /// `DCM2_high_level_pgm_d_node::update_app_pointer_from_pgm()` (0x80e220) of slot 20 of the interface
    /// (`update_application_pointer`, 0x80f2b0): the frustum pointer (+320) becomes the answer of slot 98 of the
    /// profile manager for the application pointer (+312). O(1).
    ///
    /// # Panics
    ///
    /// With no profile manager: the original reads a null pointer.
    pub fn update_app_pointer_from_pgm(&mut self, h: Id<HighLevelD>) {
        let app = self.pgm.nodes[h].app;
        let frustum = match self.pgm.manager() {
            Some(manager) => manager.frustum_pointer(app),
            None => not_ported(
                "update_app_pointer_from_pgm with no profile manager (the original reads a null pointer)",
                0x80_e220,
            ),
        };
        self.pgm.nodes[h].frustum = frustum;
    }

    /// `DCM2_idim_sys_manager::update_loop_d_gnodes` (0x68f520, slot 18 of the interface) with
    /// `DCM2_idimension_system::update_loop_d_gnodes` (0x82a350). The result is `true` for success. O(e) in the edges,
    /// plus the reset of the main partition when the edges change.
    ///
    /// The same flags and the same edges (the sense and the three g nodes of each edge) give `true` with no change.
    /// Else the reset of the main partition, the flags, `clear_edges` (0x82a0b0), and `update_edge_gnodes` (0x828d00):
    /// for each edge the coincidences between the curve and its two points
    /// (`DCM2_g_node_util::find_active_coincidence_between`, 0x607750), and the node goes into the application d list
    /// of the start, the curve, and the end. The manager deletes its two checkers in each case.
    ///
    /// # Panics
    ///
    /// For a count of 0 or less with a change: the original reads the edge −1 of an empty array.
    pub fn update_loop_d_gnodes(&mut self, h: Id<HighLevelD>, flags: [bool; 3], input: &EdgeInput<'_>) -> bool {
        let result = self.update_loop_edges(h, flags, input);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// The partition part of [`Self::update_loop_d_gnodes`] (0x82a350).
    fn update_loop_edges(&mut self, h: Id<HighLevelD>, flags: [bool; 3], input: &EdgeInput<'_>) -> bool {
        // Slot 121 of the node (`a_pgm_loop_d_node`, 0x82ba10) is `true` for the three kinds: the centroid class is a
        // loop class too (its virtual table 0xe06fb0 has the same slot).
        let n = input.senses.len();
        let node = &self.pgm.nodes[h];
        let same = [node.closed, node.flag_393, node.flag_394] == flags
            && node.edges.len() == n
            && node.edges.iter().enumerate().all(|(i, edge)| {
                edge.sense == input.senses[i]
                    && edge.start == input.starts[i]
                    && edge.end == input.ends[i]
                    && edge.curve == input.curves[i]
            });
        if same {
            return true;
        }
        let main = self.main;
        self.reset_with(main, false, false, true, false);
        let node = &mut self.pgm.nodes[h];
        [node.closed, node.flag_393, node.flag_394] = flags;
        self.clear_loop_edges(h);
        if n == 0 {
            not_ported(
                "update_edge_gnodes with no edge (the edge -1 of an empty array)",
                0x82_8d00,
            );
        }
        for i in 0..n {
            let edge = Edge {
                sense: input.senses[i],
                start: input.starts[i],
                end: input.ends[i],
                curve: input.curves[i],
                start_coincidence: self.find_active_coincidence_between(input.curves[i], input.starts[i]),
                end_coincidence: self.find_active_coincidence_between(input.curves[i], input.ends[i]),
            };
            let node = &mut self.pgm.nodes[h];
            node.edges.push(edge);
            node.coedges.push(input.coedges[i]);
            for g in [edge.start, edge.curve, edge.end].into_iter().flatten() {
                let list = &mut self.g_nodes[g].app_pgm_nodes;
                if !list.contains(&h) {
                    list.push(h);
                }
            }
        }
        true
    }

    /// `DCM2_high_level_pgm_d_node_list::update_cache(full)` (0x80dd20) on the high-level list of the main partition,
    /// from its head. O(n) in the nodes.
    ///
    /// Each node of the three loop classes has slot 50 `DCM2_pgm_loop_d_node::update_cache` (0x828ee0): the cache
    /// status 2 of the main partition (`update_cache_status`, 0x63a870), then `update_cache_for_PGM(full)` (0x80e160).
    /// A centroid (the type word 70) reads no value. Another node reads the value from the frustum function
    /// `dimension_value` of its frustum pointer if `full` is set, if the node is not rigid, or with the option 10430.
    pub(crate) fn update_high_level_cache(&mut self, full: bool) {
        for h in self.pgm.order.clone() {
            self.update_cache_status(2);
            self.update_cache_for_pgm(h, full);
        }
    }

    /// `DCM2_high_level_pgm_d_node::update_cache_for_PGM(full)` (0x80e160). O(1).
    pub(crate) fn update_cache_for_pgm(&mut self, h: Id<HighLevelD>, full: bool) {
        let node = &self.pgm.nodes[h];
        if matches!(node.kind, LoopKind::Centroid(_)) {
            return;
        }
        if full || !node.rigid || self.globals.options.get(OPTION_INCREMENTAL_RIGID) != 0 {
            let frustum = node.frustum;
            self.pgm.nodes[h].value = self.app.dimension_value(frustum);
        }
    }

    /// `DCM2_idimension_system::process_pgm_loop_dimensions` (0x82b960) of the main partition, step 12 of
    /// `pre_process_constraints` (0x644050): each loop node of the high-level list with no hub g node gets
    /// `DCM2_pgm_loop_d_node::construct` (0x82b230), which makes the hub g node and a spoke d node for each g node of
    /// the edges. O(n·e) in the nodes and their edges.
    ///
    /// The walk goes from the head of the high-level list. Slot 121 (`a_pgm_loop_d_node`) is `true` for the three
    /// kinds, and slot 333 (`get_hub_gnode`, 0x814f90) gives the hub (+384). Refer to [`Self::construct_loop`] for
    /// `construct`.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::construct_loop`].
    pub(crate) fn process_pgm_loop_dimensions(&mut self) {
        for h in self.pgm.order.clone() {
            if self.pgm.nodes[h].hub.is_none() {
                self.construct_loop(h);
            }
        }
    }

    /// The slot of the apply state of the main partition for the internal status of a high-level node: the s node +56
    /// of the node holds the g2 globals of the main partition. O(1).
    pub(crate) fn high_level_status_slot(&self) -> usize {
        crate::system::edit::status_slot(self.partition_g2(self.main).apply_state.0)
    }

    /// `DCM2_s_node::status` (0x9d6f90) of the high-level node `h`: the internal status in the slot of the apply state.
    /// O(1).
    #[must_use]
    pub fn high_level_status(&self, h: Id<HighLevelD>) -> i32 {
        self.pgm.nodes[h].s_status[self.high_level_status_slot()]
    }

    /// `DCM2_v_node::dcm_status()` (0xb86180) of the high-level node `h`: the public d status of its internal status.
    /// O(1).
    #[must_use]
    pub fn high_level_dcm_status(&self, h: Id<HighLevelD>) -> i32 {
        crate::model::status::d_node_status_of(self.high_level_status(h))
    }

    /// `DCM2_high_level_pgm_d_node_list::initialise(a1)` (0x80e2f0) of the high-level list (+2392) in
    /// `initialise_nodes` (0x640540) of the partition `p`: `DCM2_v_node::initialise(a1, true, false)` (0xb85c00) of each
    /// node, from the head. O(n) in the nodes.
    ///
    /// The two stored statuses (+84, +88) get the internal status of the state, then slot 29
    /// (`DCM2_d_node::set_status(1, false)`) writes 1 into the slot of the state, and slot 33
    /// (`DCM2_s_node::copy_status_to_computing_slots`, 0x9d6590) copies it into each slot. With manager +2224 = 1, the
    /// two previous public statuses (+220, +224) get the public status (+216). The node has no dimension data (+112).
    /// Slot 38 (`DCM2_high_level_pgm_d_node::set_rigidity`, 0x80db70) writes the byte +344 into the rigidity bit,
    /// which [`HighLevelD::rigid`] keeps with the same value. The bits of +228 have no reader in the port.
    pub fn initialise_high_level_nodes(&mut self, p: crate::model::arena::Id<crate::system::Partition>) {
        if p != self.main {
            return;
        }
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        let iteration = self.solve_iteration;
        for h in self.pgm.order.clone() {
            let node = &mut self.pgm.nodes[h];
            node.stored_status = [node.s_status[k]; 2];
            node.s_status = [1; 3];
            if iteration == 1 {
                node.previous_status = [node.status; 2];
            }
        }
    }

    /// `DCM2_high_level_pgm_d_node_list::toggle_status()` (0x80df40) for `which` 0 and `toggle_to_inter_status()`
    /// (0x80df80) for `which` 1 on the high-level list (+2392) of the partition `p`: `DCM2_v_node::toggle_status`
    /// (0xb860b0) or `toggle_to_inter_status` (0xb86100) of each node, from the head. The internal status of the state
    /// and the stored status (+84 for 0, +88 for 1) change places, then +216 changes places with +224 (0) or +220 (1).
    /// O(n) in the nodes.
    pub(crate) fn high_level_toggle_status(
        &mut self,
        p: crate::model::arena::Id<crate::system::Partition>,
        which: usize,
    ) {
        if p != self.main {
            return;
        }
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        for h in self.pgm.order.clone() {
            let node = &mut self.pgm.nodes[h];
            std::mem::swap(&mut node.s_status[k], &mut node.stored_status[which]);
            std::mem::swap(&mut node.status, &mut node.previous_status[1 - which]);
        }
    }

    /// `DCM2_high_level_pgm_d_node_list::activate()` (0x80dc80) on the high-level list (+2392) of the partition `p`:
    /// `DCM2_high_level_pgm_d_node::activate(true)` (0x80dc00) of each node, from the head. Slot 157
    /// (`set_n_constraints`) is the empty base function, slot 29 (`set_status(1, false)`) writes 1 into the slot of
    /// the state, and slot 33 (`copy_status_to_computing_slots`) copies it into each slot. O(n) in the nodes.
    pub(crate) fn activate_high_level_nodes(&mut self, p: crate::model::arena::Id<crate::system::Partition>) {
        if p != self.main {
            return;
        }
        for h in self.pgm.order.clone() {
            self.pgm.nodes[h].s_status = [1; 3];
        }
    }

    /// `DCM2_high_level_pgm_d_node_list::inter_eq_current()` (0x80dfc0) on the high-level list (+2392) of the
    /// partition `p`: `DCM2_v_node::inter_eq_current` (0xb86220) of each node, from the head. The stored status +88
    /// gets the current status (`DCM2_s_node::current_status`, the slot 0), and +220 gets +216. The node has no
    /// dimension data. O(n) in the nodes.
    pub(crate) fn high_level_inter_eq_current(&mut self, p: crate::model::arena::Id<crate::system::Partition>) {
        if p != self.main {
            return;
        }
        for h in self.pgm.order.clone() {
            let node = &mut self.pgm.nodes[h];
            node.stored_status[1] = node.s_status[0];
            node.previous_status[0] = node.status;
        }
    }

    /// `DCM2_pgm_loop_d_node::satisfied(option, 0, false)` (slot 107, 0x828b50) of the loop node `h`. O(e) in the
    /// edges of the loop.
    ///
    /// A variable dimension (+400) is satisfied. A node with no hub (+384) is not. Else the hub gives the value v of
    /// the edges of the loop (slot 368, `calculate_current_value(0, 0, null)`, refer to
    /// [`Self::calculate_current_value_of_loop`]), and V is the value of the node (+336). With L the linear resolution
    /// (the manager globals of the node at +64, then +88; `gdb` measured 1e-8 in the pgm seed 4866, where the linear
    /// accuracy of the g2 globals was 2.8e-12): a length (slot 335) is satisfied if L > |V − v|. An area is satisfied
    /// if L > |V − v|, or else if L > |√|V| − √|v||. The compares are `comisd` with `ja`, thus a NaN gives `false`.
    ///
    /// # Panics
    ///
    /// For a centroid: its hub is a `DCM2_pgm_centroid_hub_g_node`, with its own slot 368 (0x8393d0).
    pub(crate) fn loop_node_satisfied(&mut self, h: Id<HighLevelD>) -> bool {
        let node = &self.pgm.nodes[h];
        if node.variable.is_some() {
            return true;
        }
        let Some(hub) = node.hub else {
            return false;
        };
        let (kind, target) = (node.kind, node.value);
        if matches!(kind, LoopKind::Centroid(_)) {
            not_ported(
                "the satisfied test (slot 107, 0x828b50) of a loop centroid (DCM2_pgm_centroid_hub_g_node::\
                 calculate_current_value)",
                0x83_93d0,
            );
        }
        let value = self.calculate_current_value_of_loop(hub);
        let lg = self.globals.resolutions.linear;
        if lg > (target - value).abs() {
            return true;
        }
        if kind == LoopKind::Length {
            return false;
        }
        lg > (d3u::maths::sqrt(target.abs()) - d3u::maths::sqrt(value.abs())).abs()
    }

    /// `DCM2_pgm_loop_d_node::clear_edges` (0x82a0b0): the node leaves the application d list of the g nodes of its
    /// edges (`DCM2_g_node::remove_application_d_node`, 0x5e71a0), and the two arrays become empty. O(e) in the edges.
    pub(crate) fn clear_loop_edges(&mut self, h: Id<HighLevelD>) {
        let node = &mut self.pgm.nodes[h];
        let edges = std::mem::take(&mut node.edges);
        node.coedges.clear();
        for edge in edges {
            for g in [edge.start, edge.end, edge.curve].into_iter().flatten() {
                self.g_nodes[g].app_pgm_nodes.retain(|&other| other != h);
            }
        }
    }

    /// `DCM2_g_node_util::find_active_coincidence_between(a, b)` (0x607750): the d node of the first bond of `a`, from
    /// the head of its bond list, that is a coincidence with `b` at its other end. The walk passes each bond that is
    /// passive with a passive partner. A null `a` gives `None`, because the slot gives no curve (the original reads
    /// +168 of a null pointer only for a null curve, which the generator does not give). O(b) in the bonds of `a`.
    pub(crate) fn find_active_coincidence_between(
        &self,
        a: Option<Id<GNode>>,
        b: Option<Id<GNode>>,
    ) -> Option<Id<DNode>> {
        let a = a?;
        let list = self.g_nodes[a].bonds;
        nodes_of(&self.bonds, &self.bond_lists, list)
            .into_iter()
            .find_map(|bond| {
                let pair = self.bonds[bond].pair?;
                if self.bonds[bond].passive && self.bonds[pair].passive {
                    return None;
                }
                let d = self.bonds[bond].d_node;
                (self.d_nodes[d].kind == ConstraintKind::COINCIDENT && Some(self.bonds[pair].g_node) == b).then_some(d)
            })
    }
}
