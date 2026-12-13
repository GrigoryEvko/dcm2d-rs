//! The dependee solver: `DCM2_dependee_solver` (0x28 bytes, constructor 0x352860) and the `DCM2_ds_data` of a
//! partition (+3256).
//!
//! # The original
//!
//! A dependee solver finds how the dependees of a g node move when the node moves. The g node keeps it at +368
//! (`DCM2_g_node::initialise_dependee_solver`, 0x35a660): only a PGM loop hub (the type 24) and a regenerated
//! parametric of the type 4 get one. A hub also makes a second solver at +672 in its `resolvable` (0x83fe10), with
//! the stacks of its computing g nodes (`initialise(stack, stack)`, 0x35a270).
//!
//! The solver works on copies. Each partition has one `DCM2_ds_data`: +0 the partition, +8 a second
//! `DCM2_idimension_system` (the "ds system"), +16 the counter of the copies, +20 the count of the solvers, and +24 a
//! transform. The first solver makes the ds system (`add_solver`, 0x3526c0), and the destructor of the last one
//! deletes it (`remove_solver`, 0x3527f0). The ds system is not in the partition list of the manager.
//!
//! `initialise()` (0x35a580) has three steps:
//!
//! 1. `copy_graph` (0x3591a0): for each curve of the dependees (`set_flag_on_dependees`, 0x351730) with two or more
//!    coincident dependee points, `add_dependee` (0x358f50) copies the curve and each point into the unknown list of
//!    the ds system (`copy`, 0x353dd0: a `DCM2_ds_g_node` with an internal geometry and the original at +528). The
//!    copy of a point gets an IDENTICAL to each copy of a point that is identical to its original
//!    (`constrain_to_edges`, 0x3561a0), and each point a COINCIDENT to the curve (`make_coincident`, 0x358c10). The
//!    d nodes go into the system dimension list (+144) of the ds system.
//! 2. `prune_graph` (0x352d80): for a hub, the d nodes between two fixed points (`prune_between_fixed_points`,
//!    0x352af0), and on each curve the d nodes between two fixed g nodes and the second COINCIDENT to one identity
//!    class get `prune(14)`.
//! 3. `resolve_graph` (0x35a0d0): a small level-1 resolve with its own heap (`sort_criterion`, 0x3504a0) and its own
//!    index (`resolvability_index`, 0x3504e0). Each step moves the unknown nodes into the heap
//!    (`empty_unknown_list`, 0x356430) and resolves the best node (`resolve_best_level_1`, 0x356b10). The result is
//!    `true` if each copy is resolved.
//!
//! Then the resolved list goes to the g node list of the solver (+16) and the system dimension list to its d node
//! list (+24), each node to the tail. The compute (`compute_dependees` 0x3566a0, `ds_compute` 0x356560, and
//! `update_originals_from_copies` 0x352a30) reads these lists.
//!
//! # The port
//!
//! - [`DsData`] is the field [`Partition::ds`]. The ds system is a partition of the arena that is not in the
//!   partition list (`System::new_unlisted_partition`). Its lists are in the owner maps, thus `partition_of` gives
//!   the ds system for each copy. The transform +24 has a reader only for a regenerated parametric (`reset`,
//!   0x3531c0), which the port does not have.
//! - A [`DependeeSolver`] is an entry of [`System::dependee_solvers`]. The g node keeps its id
//!   ([`GNode::dependee_solver`]), and a copy keeps its original ([`GNode::ds_master`]). The original of a copied d
//!   node (`DCM2_ds_d_node` +312) is in [`DependeeSolver::d_masters`].
//! - The copies, the d nodes, and the resolve use the functions of the main resolve with the ds system as the
//!   partition: the g node constructor, slot 194, `make_constraint`, `prune(14)`, `passify`, and `resolve_common`.
//!   Thus the copies take handles and creation numbers as in the original.
//! - Only a hub reaches the solver: `DCM2_g_node::initialise_dependee_solver` (+368), and the solvers of the
//!   computing g nodes and of the edge chains of its `resolvable` (`initialise(supporting, computing)`, 0x35a270,
//!   with `copy_graph(supporting, computing)`, 0x359620). The solver +368 of a hub comes two times in a solve: the
//!   construct of the hub makes it, slot 194 (`DCM2_g_node::initialise`, 0x5fa9b0) of `initialise_nodes` deletes
//!   it, and `initialise_dependee_solvers` (0x727000) of `prepare_for_resolve` makes it again with the byte +247 of
//!   the manager globals, which is 1 by default (measured with `gdb` in the pgm seed 3628: 88 handles of copies and
//!   COINCIDENT d nodes in each internal evaluate).
//! - The paths with no port stop with their address: the copies of the curve types other than a point, a line, and
//!   a circle, a COINCIDENT with a help point, and a subdiagram of the resolve. The compute is in
//!   [`super::dependee_compute`].

use std::collections::{HashMap, HashSet};

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, FixedState, GNode, Geometry};
use super::{Partition, System};
use crate::model::arena::{Arena, Id};
use crate::model::geometry::GeometryValue;
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, move_to_tail, nodes_of};
use crate::model::status::NodeStatus;

/// The task of the open paths of the module.
const TASK: &str = "C.1mc";

/// The geometry types of the curves that `copy_graph` (0x3591a0) copies: the bits of 0x3C107E (the types 1 thru 6,
/// 12, and 18 thru 21).
const COPIED_CURVES: u32 = 0x003C_107E;

/// Bit 0 of the flag word +296 of a d node: an identity (`set_identity`).
const D_IDENTITY: u32 = 1;

/// Stop at a path of the dependee solver with no port: `what` names the path, and `address` the function of the
/// original.
///
/// # Panics
///
/// Always.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of the dependee solver has no port (task {TASK})")
}

/// The `DCM2_ds_data` of a partition (+3256): the second partition of its dependee solvers.
#[derive(Clone, Copy, Debug, Default)]
pub struct DsData {
    /// The ds system (+8): a partition that is not in the partition list, or `None` with no solver
    pub system: Option<Id<Partition>>,
    /// The counter of the copies (+16): each copy gets the next value as its identity class (+144).
    /// `remove_solver` writes 0 with the ds system.
    pub copies: i32,
    /// The count of the solvers (+20)
    pub solvers: i32,
}

/// A `DCM2_dependee_solver` (0x28 bytes).
#[derive(Debug)]
pub struct DependeeSolver {
    /// The g node of the solver (+0)
    pub owner: Id<GNode>,
    /// The partition whose `DCM2_ds_data` the solver uses (+8)
    pub data: Id<Partition>,
    /// The copies in the sequence of the compute (+16, a `DCM2_ds_g_node_list` of the ds system)
    pub nodes: Id<NodeList<GNode>>,
    /// The d nodes between the copies (+24, a `DCM2_node_list` of the ds system)
    pub d_nodes: Id<NodeList<DNode>>,
    /// The original of each copied d node: `DCM2_ds_d_node` +312 (`master_dnode`, 0x35a710)
    pub d_masters: HashMap<Id<DNode>, Id<DNode>>,
    /// The heap of `resolve_graph` (+32): only during the resolve
    heap: Option<DsHeap>,
}

/// The heap of `resolve_graph` (0x35a0d0) and its objects.
#[derive(Debug, Default)]
struct DsHeap {
    /// The heap (`DCM2_heap` with `sort_criterion`, 0x3504a0)
    heap: Heap<DsHeapItem>,
    /// The objects (`DCM2_g_heap_object`, 0x30 bytes)
    items: Arena<DsHeapItem>,
}

/// A `DCM2_g_heap_object` of [`DsHeap`].
#[derive(Clone, Copy, Debug)]
struct DsHeapItem {
    /// The heap index (+8)
    index: i32,
    /// The g node (+16)
    node: Id<GNode>,
    /// The key (+24): the resolvability index
    key: f64,
}

impl HeapItem for DsHeapItem {
    fn heap_index(&self) -> i32 {
        self.index
    }
    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

/// `sort_criterion(a, b)` (0x3504a0): `true` if `b` must stay nearer to the root than `a`, with the relative
/// tolerance `tol` of the manager globals of the node of `a` (+64, its +104). O(1).
fn sort_criterion(a: &DsHeapItem, b: &DsHeapItem, tol: f64) -> bool {
    b.key - (b.key.abs() + 1.0) * tol <= a.key
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::initialise_dependee_solver()` (0x35a660) of the g node `g`. O(n log n) in the copies.
    ///
    /// A regenerated parametric of a type other than 5 and 6, or a node of the type 24 that is not a regenerated
    /// parametric, gets a new solver (+368), and `initialise()` runs. A `false` result deletes the solver again, and
    /// +368 becomes null.
    ///
    /// Measured with `gdb` in `cb_parametric_extensions`: the solver of the regenerated parametric (the type 4) fails
    /// in `copy_graph` (no `add_dependee`), and +368 becomes null.
    ///
    /// # Panics
    ///
    /// For a regenerated parametric whose `initialise()` succeeds: the solve with its copies (`reset` of the transform
    /// +24, the compute of the dependees of a parametric) has no port. And for the stops of
    /// [`Self::dependee_solver_initialise`].
    pub(crate) fn initialise_dependee_solver(&mut self, g: Id<GNode>) {
        let kind = self.geometry(g).kind.0;
        let regenerated = self.a_regenerated_parametric(g, false);
        if regenerated {
            if matches!(kind, 5 | 6) {
                return;
            }
        } else if kind != GeometryKind::PGM_LOOP_HUB_NODE.0 {
            return;
        }
        let id = self.new_dependee_solver(g);
        self.g_nodes[g].dependee_solver = Some(id);
        if !self.dependee_solver_initialise(id) {
            self.drop_dependee_solver(id);
            self.g_nodes[g].dependee_solver = None;
            return;
        }
        if regenerated {
            not_ported(
                "the dependee solver of a regenerated parametric with its copies (the compute of the dependees of a \
                 parametric)",
                0x35_a660,
            );
        }
    }

    /// `DCM2_g_node_list::initialise_dependee_solvers()` (0x727000) of the list `list`, from the head: each node gets
    /// [`Self::initialise_dependee_solver`], and the member list of a set of the application (slot 208) gets the
    /// same walk after its set. `prepare_for_resolve` (0x64eaf0) and `constraint_balance` (0x64d670) call it on the
    /// unknown list when the manager globals byte +247 (`DCM2_set_maintain_dependee_constraints`, 1 by default) is
    /// set. O(n) in the nodes, plus the solvers of the hubs.
    ///
    /// # Panics
    ///
    /// For a resolved set (slot 208 of a `DCM2_resolved_set`, which no partition list of the slice holds at this
    /// point), and where [`Self::initialise_dependee_solver`] panics.
    pub(crate) fn initialise_dependee_solvers(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.initialise_dependee_solver(g);
            if self.g_nodes[g].set.is_some() {
                not_ported(
                    "initialise_dependee_solvers (0x727000) of the member list of a resolved set",
                    0x72_7000,
                );
            }
            if self.g_nodes[g].app_set.is_some() {
                let members = self.set_members_list(g);
                self.initialise_dependee_solvers(members);
            }
        }
    }

    /// `DCM2_dependee_solver(g)` (0x352860): a new solver of the g node `owner`, with `add_solver` of the
    /// `DCM2_ds_data` of the partition of `owner` and the two empty lists of the ds system. O(1) amortized.
    pub(crate) fn new_dependee_solver(&mut self, owner: Id<GNode>) -> Id<DependeeSolver> {
        let p = self.partition_of(owner);
        self.ds_add_solver(p);
        let ds = self.partitions[p].ds.system.expect("add_solver makes the ds system");
        let nodes = self.g_lists.insert(NodeList::new());
        self.owner.insert(nodes, ds);
        let d_nodes = self.d_lists.insert(NodeList::new());
        self.d_owner.insert(d_nodes, ds);
        self.dependee_solvers.insert(DependeeSolver {
            owner,
            data: p,
            nodes,
            d_nodes,
            d_masters: HashMap::new(),
            heap: None,
        })
    }

    /// `DCM2_ds_data::add_solver()` (0x3526c0) of the partition `p`: the count of the solvers increases by 1. The
    /// first solver makes the ds system with the solving mode of `p`. O(1) amortized.
    fn ds_add_solver(&mut self, p: Id<Partition>) {
        self.partitions[p].ds.solvers += 1;
        if self.partitions[p].ds.system.is_none() {
            let ds = self.new_unlisted_partition();
            self.partitions[p].ds.system = Some(ds);
            let mode = self.partitions[p].mode;
            self.set_solving_mode(ds, mode);
        }
    }

    /// `~DCM2_dependee_solver()` (0x352900) of the solver `id`: slot 21 (`erase`) of each d node of its list, then of
    /// each copy, from the head, and `remove_solver` (0x3527f0). O(n) in the copies and their bonds.
    ///
    /// The original writes 0 into +32 of each geometry of a copy first: the copies are internal, thus the byte has
    /// that value already.
    pub(crate) fn drop_dependee_solver(&mut self, id: Id<DependeeSolver>) {
        let solver = self.dependee_solvers.remove(id).expect("a live dependee solver");
        while let Some(d) = self.d_lists[solver.d_nodes].head() {
            self.erase_d_node(d);
        }
        while let Some(g) = self.g_lists[solver.nodes].head() {
            self.erase_g_node(g);
        }
        self.owner.remove(&solver.nodes);
        self.g_lists.remove(solver.nodes);
        self.d_owner.remove(&solver.d_nodes);
        self.d_lists.remove(solver.d_nodes);
        let p = solver.data;
        self.partitions[p].ds.solvers -= 1;
        if self.partitions[p].ds.solvers == 0 {
            if let Some(ds) = self.partitions[p].ds.system.take() {
                self.delete_ds_system(ds);
            }
            self.partitions[p].ds.copies = 0;
        }
    }

    /// The destructor of the ds system in `remove_solver` (0x3527f0). O(1).
    ///
    /// # Panics
    ///
    /// If a list of the ds system holds a node: the erase of the nodes that a failed `initialise` leaves in the ds
    /// system has no port.
    fn delete_ds_system(&mut self, ds: Id<Partition>) {
        let q = &self.partitions[ds];
        let g_lists = [
            Some(q.unknown),
            Some(q.resolved),
            Some(q.unresolved),
            q.plan.level_1_list,
            q.plan.unresolvable,
        ];
        let d_lists = [
            q.dimensions,
            q.system_dimensions,
            q.pre_res_dimensions,
            q.pre_res_system_dimensions,
            q.auto_dimensions,
        ];
        let empty = g_lists.iter().flatten().all(|&l| self.g_lists[l].is_empty())
            && d_lists.iter().all(|&l| self.d_lists[l].is_empty());
        if !empty {
            not_ported(
                "the destructor of a ds system with nodes (DCM2_idimension_system::~DCM2_idimension_system in \
                 DCM2_ds_data::remove_solver)",
                0x35_27f0,
            );
        }
        if self.g2_owner == ds {
            let main = self.main;
            self.use_g2(main);
        }
        for list in g_lists.into_iter().flatten() {
            self.owner.remove(&list);
            self.g_lists.remove(list);
        }
        for list in d_lists {
            self.d_owner.remove(&list);
            self.d_lists.remove(list);
        }
        self.partitions.remove(ds);
    }

    /// The ds system of the solver `id`. O(1).
    pub(super) fn ds_system(&self, id: Id<DependeeSolver>) -> Id<Partition> {
        let p = self.dependee_solvers[id].data;
        self.partitions[p]
            .ds
            .system
            .expect("a dependee solver has its ds system")
    }

    /// `DCM2_dependee_solver::initialise()` (0x35a580) of the solver `id`: `copy_graph`, `prune_graph`, and
    /// `resolve_graph`. With a `true` result, the resolved list of the ds system goes to the g node list of the
    /// solver and the system dimension list to its d node list, each node to the tail, from the head. O(n log n) in
    /// the copies.
    ///
    /// The first call `set_apply_transforms(state)` of the g2 globals of the ds system gives the state that it has,
    /// thus it does not change it.
    pub(crate) fn dependee_solver_initialise(&mut self, id: Id<DependeeSolver>) -> bool {
        if !self.ds_copy_graph(id) {
            return false;
        }
        self.ds_prune_graph(id);
        if !self.ds_resolve_graph(id) {
            return false;
        }
        self.ds_take_lists(id);
        true
    }

    /// `DCM2_dependee_solver::initialise(supporting, computing)` (0x35a270) of the solver `id`, which a hub makes at
    /// +672 for its computing g nodes. O(n log n) in the copies.
    ///
    /// 1. [`Self::ds_copy_graph_stacks`]. A `false` result gives `false`.
    /// 2. Each supporting node from the top of the stack: its substitute (`find_substitute(g, true)`, the first copy
    ///    of the unknown list of the ds system with the split original of `g`, else `g`) that is not fixed (+140)
    ///    gets slot 86 (`fix`). A system node (slot 55) is not fixed if slot 140 (`interp_var_g`) gives `true`, or if
    ///    it is a line that a spline depends on through an interpolation condition of the duration 1 (the original
    ///    searches the ic list of the spline).
    /// 3. `prune_graph` (always `true`) and `resolve_graph`, then the moves of the lists as in `initialise()`.
    ///
    /// # Panics
    ///
    /// For a line copy with a dependence d node (the types 15 and 24) from a spline: the search of the ic list of the
    /// spline has no port. For the stops of [`Self::fix_g_node`], [`Self::ds_prune_graph`], and
    /// [`Self::ds_resolve_graph`].
    pub(crate) fn dependee_solver_initialise_stacks(
        &mut self,
        id: Id<DependeeSolver>,
        supporting: &[Id<GNode>],
        computing: &[Id<GNode>],
    ) -> bool {
        if !self.ds_copy_graph_stacks(id, supporting, computing) {
            return false;
        }
        let ds = self.ds_system(id);
        let unknown = self.partitions[ds].unknown;
        for &g in supporting.iter().rev() {
            let substitute = self.ds_find_substitute_in(unknown, g);
            if self.g_nodes[substitute].fixed == FixedState::FIXED {
                continue;
            }
            // Slot 140 of each g node class of the port is the base `interp_var_g`, thus the test passes.
            if self.system_node(substitute) && self.geometry(substitute).kind == GeometryKind::LINE {
                for h in self.active_bonds(substitute) {
                    let d = self.bonds[h].d_node;
                    if matches!(self.d_nodes[d].kind.0, 15 | 24)
                        && self.geometry(self.other_node(h)).kind == GeometryKind::SPLINE
                    {
                        not_ported(
                            "the search of the ic list of a spline for a line in DCM2_dependee_solver::initialise(stack, \
                             stack)",
                            0x35_a270,
                        );
                    }
                }
            }
            self.fix_g_node(substitute);
        }
        self.ds_prune_graph(id);
        if !self.ds_resolve_graph(id) {
            return false;
        }
        self.ds_take_lists(id);
        true
    }

    /// `DCM2_g_node::fix()` (slot 86, 0x5f74f0) of a node in the initialise of a dependee solver. O(b).
    ///
    /// A system node (slot 55), a node of a lock (`fixing_by_lock`), or a part child takes the short path: a fixed
    /// node becomes free (2), each other node fixed (0), with slot 93 (`update_unmovable_status`). `now_fixed`
    /// changes only the deduce tables (task B.6).
    ///
    /// # Panics
    ///
    /// For an application node: the long path of `fix` in a resolve has no port.
    fn fix_g_node(&mut self, g: Id<GNode>) {
        if !self.system_node(g) && !self.fixing_by_lock(g) {
            not_ported(
                "DCM2_g_node::fix of an application node that is a supporting node of a hub (the long path) in \
                 DCM2_dependee_solver::initialise(stack, stack)",
                0x5f_74f0,
            );
        }
        let state = if self.g_nodes[g].fixed == FixedState::FIXED {
            FixedState::FREE
        } else {
            FixedState::FIXED
        };
        self.set_fixed_state(g, state, 0);
    }

    /// The end of the two `initialise` functions (0x35a580, 0x35a270): the moves of the resolved list and of the
    /// system dimension list of the ds system into the lists of the solver. O(n).
    fn ds_take_lists(&mut self, id: Id<DependeeSolver>) {
        let ds = self.ds_system(id);
        let (nodes, d_nodes) = (self.dependee_solvers[id].nodes, self.dependee_solvers[id].d_nodes);
        let resolved = self.partitions[ds].resolved;
        while let Some(g) = self.g_lists[resolved].head() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(nodes), None);
            move_to_tail(&mut self.g_nodes, &mut self.g_lists, g);
        }
        let dims = self.partitions[ds].system_dimensions;
        while let Some(d) = self.d_lists[dims].head() {
            move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(d_nodes), None);
            move_to_tail(&mut self.d_nodes, &mut self.d_lists, d);
        }
    }

    /// `DCM2_dependee_solver::copy_graph()` (0x3591a0) of the solver `id`. The result is `true` if one
    /// `add_dependee` gives `true`. O(c·b) in the dependee curves and their bonds.
    ///
    /// 1. A dependence loop from the owner (`DCM2_g_node_util::found_dependence_loop`) gives `false`.
    /// 2. The dependees of the owner ([`Self::stack_dependees`]) from the top of the stack: each curve of the types
    ///    of 0x3C107E with no copy in the unknown list of the ds system walks its bonds, active and passive, from
    ///    the tail of the list. A COINCIDENT whose other g node is a point of the dependees and has no flag of the
    ///    curve gets its bond pushed. With two or more bonds, `add_dependee` follows.
    ///
    /// The flag of `add_dependee` is one flag for the full walk.
    pub(crate) fn ds_copy_graph(&mut self, id: Id<DependeeSolver>) -> bool {
        let owner = self.dependee_solvers[id].owner;
        if self.found_dependence_loop_from(owner) {
            return false;
        }
        let dependees = self.stack_dependees(owner);
        self.ds_copy_dependees(id, &dependees)
    }

    /// `DCM2_dependee_solver::copy_graph(supporting, computing)` (0x359620) of the solver `id`: the result is `true`
    /// if one `add_dependee` gives `true`. O(c·b) in the curves and their bonds.
    ///
    /// The stack of the dependees gets each node of `supporting`, then of `computing` (each from the top) that it
    /// does not hold. A parametric, a spline, or a conic (the types 4 thru 6) also pushes its dependees
    /// (`set_flag_on_dependees`). Then the walk of [`Self::ds_copy_graph`] over that stack. Different from
    /// `copy_graph()`, this function has no test of a dependence loop.
    fn ds_copy_graph_stacks(
        &mut self,
        id: Id<DependeeSolver>,
        supporting: &[Id<GNode>],
        computing: &[Id<GNode>],
    ) -> bool {
        let mut dependees: Vec<Id<GNode>> = Vec::new();
        for &g in supporting.iter().rev().chain(computing.iter().rev()) {
            if dependees.contains(&g) {
                continue;
            }
            dependees.push(g);
            if matches!(self.geometry(g).kind.0, 4..=6) {
                self.push_dependees(g, &mut dependees);
            }
        }
        self.ds_copy_dependees(id, &dependees)
    }

    /// The walk of the two `copy_graph` functions (0x3591a0, 0x359620) over the stack `dependees` from the top: each
    /// curve of the types of 0x3C107E with no copy in the unknown list of the ds system and with two or more
    /// coincident points of the stack ([`Self::coincident_dependee_bonds`]) gets `add_dependee`. The result is `true`
    /// if one `add_dependee` gives `true`. The flag of `add_dependee` is one flag for the full walk. O(c·b).
    fn ds_copy_dependees(&mut self, id: Id<DependeeSolver>, dependees: &[Id<GNode>]) -> bool {
        let mut flag: HashSet<Id<GNode>> = HashSet::new();
        let mut added = 0;
        for &g in dependees.iter().rev() {
            let kind = self.geometry(g).kind.0;
            let copied = u32::try_from(kind).is_ok_and(|bit| bit <= 21 && COPIED_CURVES >> bit & 1 != 0);
            if !copied || self.ds_find_copy(id, g).is_some() {
                continue;
            }
            let bonds = self.coincident_dependee_bonds(g, dependees);
            if bonds.len() > 1 && self.ds_add_dependee(id, g, &bonds, &mut flag) {
                added += 1;
            }
        }
        added > 0
    }

    /// The bonds of the COINCIDENT d nodes (the type 6) from the curve `g` to the points of `dependees`, in the
    /// sequence of the pushes of `copy_graph` (0x3591a0, decompiled lines 92 thru 190): the walk goes over each bond
    /// of `g`, active or passive, from the tail of the list. A second flag takes each point one time. O(b·r) in the
    /// bonds and the dependees.
    pub(crate) fn coincident_dependee_bonds(&self, g: Id<GNode>, dependees: &[Id<GNode>]) -> Vec<Id<Bond>> {
        let mut points: Vec<Id<GNode>> = Vec::new();
        let mut bonds = Vec::new();
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .rev()
        {
            let bond = &self.bonds[h];
            if self.d_nodes[bond.d_node].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let Some(pair) = bond.pair else {
                continue;
            };
            let other = self.bonds[pair].g_node;
            if self.geometry(other).kind == GeometryKind::POINT
                && dependees.contains(&other)
                && !points.contains(&other)
            {
                points.push(other);
                bonds.push(h);
            }
        }
        bonds
    }

    /// The copy of the original `master` in the unknown list of the ds system of the solver `id`: the first node
    /// from the head whose slot 191 (`master_gnode`) is `master`. O(n) in the copies.
    fn ds_find_copy(&self, id: Id<DependeeSolver>, master: Id<GNode>) -> Option<Id<GNode>> {
        let ds = self.ds_system(id);
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[ds].unknown)
            .into_iter()
            .find(|&c| self.g_nodes[c].ds_master == Some(master))
    }

    /// `DCM2_dependee_solver::add_dependee(curve, bonds, flag)` (0x358f50, after the test of 0x359180 that the stack
    /// holds two or more bonds). `bonds` is in the sequence of the pushes, and the loop reads it from the top. The
    /// result is always `true`. O(k·n) in the bonds and the copies.
    ///
    /// 1. The copy of the curve: the copy of the unknown list, else [`Self::ds_copy`].
    /// 2. For each bond: the copy of its point, else a new copy with `constrain_to_edges(copy, flag)`. The copy gets
    ///    `flag`. Then, unless an active bond of the curve copy has a d node whose dependee is the point copy (no
    ///    COINCIDENT has one), `make_coincident(curve copy, point copy, bond)`.
    fn ds_add_dependee(
        &mut self,
        id: Id<DependeeSolver>,
        curve: Id<GNode>,
        bonds: &[Id<Bond>],
        flag: &mut HashSet<Id<GNode>>,
    ) -> bool {
        let curve_copy = match self.ds_find_copy(id, curve) {
            Some(c) => c,
            None => self.ds_copy(id, curve),
        };
        for &h in bonds.iter().rev() {
            let point = self.other_node(h);
            let point_copy = match self.ds_find_copy(id, point) {
                Some(c) => c,
                None => {
                    let c = self.ds_copy(id, point);
                    self.ds_constrain_to_edges(id, c, flag);
                    c
                }
            };
            flag.insert(point_copy);
            let linked = self
                .active_bonds(curve_copy)
                .into_iter()
                .any(|b| self.d_dependee(self.bonds[b].d_node) == Some(point_copy));
            if !linked {
                self.ds_make_coincident(id, curve_copy, point_copy, h);
            }
        }
        true
    }

    /// `DCM2_dependee_solver::copy(g)` (0x353dd0) of the original `master` into the unknown list of the ds system of
    /// the solver `id`. O(1) amortized.
    ///
    /// 1. A `DCM2_ds_g_node` of the type of `master` with a new internal geometry from the present values of
    ///    `master` (`copy_point` 0x3534e0, `copy_line` 0x3535f0, `copy_circle` 0x353730), at the head of the list,
    ///    with `master` at +528. Then `DCM2_geometry::store_in_cache` (0x8251c0): with the positions caches of the
    ///    PGM, the copy gets an entry, and the entry writes the position without the transform into the copy.
    /// 2. Slot 194 (`initialise`).
    /// 3. `DCM2_g_node::ds_update` (0x356a00) of a geometry.
    /// 4. The identity class (+144) is the next value of the counter of the `DCM2_ds_data`.
    ///
    /// # Panics
    ///
    /// For the types other than a point, a line, a circle, and a spline ([`Self::ds_copy_spline`]).
    fn ds_copy(&mut self, id: Id<DependeeSolver>, master: Id<GNode>) -> Id<GNode> {
        let ds = self.ds_system(id);
        let kind = self.geometry(master).kind;
        if kind == GeometryKind::SPLINE {
            let copy = self.ds_copy_spline(id, master);
            return self.ds_copy_end(id, copy);
        }
        let view = self.bond_globals().view;
        let value = {
            let gb = self.bond_geometry(master);
            match kind.0 {
                0 => GeometryValue::Point {
                    position: gb.value(&view),
                },
                1 => GeometryValue::Line {
                    point: gb.line_base_point(&view),
                    direction: gb.line_direction(&view, true, true),
                },
                2 | 12 => GeometryValue::Circle {
                    centre: gb.value(&view),
                    radius: gb.radius(&view),
                },
                3 => not_ported("DCM2_dependee_solver::copy_ellipse", 0x35_3860),
                4 => not_ported(
                    "DCM2_dependee_solver::copy_parametric or copy_copy_parametric",
                    0x35_5210,
                ),
                6 => not_ported("DCM2_dependee_solver::copy_conic", 0x35_3fb0),
                18..=21 => not_ported("DCM2_dependee_solver::copy of an offset curve", 0x35_5cc0),
                _ => not_ported("DCM2_dependee_solver::copy of a type with no copy function", 0x35_3dd0),
            }
        };
        // `copy_circle` makes a `DCM2_circle` of the type 2 also for a fixed-radius circle (12).
        let copy_kind = if kind.0 == 12 { GeometryKind::CIRCLE } else { kind };
        let mut geometry = Geometry::new(copy_kind, AppPtr::NULL, true);
        geometry.cached = Some(value);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let copy = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[ds].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, copy, Some(unknown), None);
        self.g_nodes[copy].ds_master = Some(master);
        // `copy_point`, `copy_line`, and `copy_circle` call `store_in_cache` after the g node constructor. The second
        // call at the end of `copy` finds the entry.
        self.store_in_cache(copy);
        self.ds_copy_end(id, copy)
    }

    /// The end of `DCM2_dependee_solver::copy(g)` (0x353dd0) for the new copy `copy`: slot 194, `ds_update` of a
    /// geometry, and the next identity class of the counter of the `DCM2_ds_data`. O(1) for a point, a line, or a
    /// circle, O(n) in the control points of a spline.
    fn ds_copy_end(&mut self, id: Id<DependeeSolver>, copy: Id<GNode>) -> Id<GNode> {
        let ds = self.ds_system(id);
        self.initialise_g_node(ds, copy);
        if !self.geometry(copy).is_not_geometry() {
            self.ds_update(copy);
        }
        self.ds_next_identity_class(id, copy);
        copy
    }

    /// The counter of the copies (+16 of the `DCM2_ds_data`) increases by 1, and `g` gets its value as its identity
    /// class (+144). O(1).
    fn ds_next_identity_class(&mut self, id: Id<DependeeSolver>, g: Id<GNode>) {
        let counter = &mut self.partitions[self.dependee_solvers[id].data].ds.copies;
        *counter += 1;
        self.g_nodes[g].identity_class = *counter;
    }

    /// `DCM2_dependee_solver::copy_spline(g, list)` (0x354730) of the spline `master` into the unknown list of the ds
    /// system of the solver `id`. O(n) in the control points.
    ///
    /// 1. The `DCM_bs_data` of the copy: the mask `RIGIDITY`, `RATIONALITY`, `DEGREE`, `KNOT_VECTOR`, `CP_N`,
    ///    `CP_G_NODES`, and `CP_WEIGHTS`; the rigidity 3 (`FLEXIBLE`); the rational flag of the spline (slot 139); the
    ///    degree (the order of slot 140, minus 1); the n + order knots (slot 144) and the n weights (slot 143) of the
    ///    curve, for the n control points of the node data (+328).
    /// 2. Each control point i: a control g node gets its copy of the unknown list, else a new copy
    ///    ([`Self::ds_copy`]). A control vector gets a new internal point at the control point (slot 142 with
    ///    `(i, false, true)`: (w·x / w, w·y / w), or (0, 0) for w ≤ 0) at the head of the unknown list, with no
    ///    original, `store_in_cache`, slot 194, and the next identity class.
    /// 3. A copy of the `DCM2_spline` of `master` (the curve, its copies, and its limits) in a new `DCM2_ds_g_node` of
    ///    the type 5 at the head of the unknown list, with `master` at +528. The spline of an application has no
    ///    extension, thus the copy has none.
    /// 4. The node data `DCM2_spline_g_node_data(g, data, status)` ([`Self::write_spline_data`]), and
    ///    `store_in_cache`.
    /// 5. A DEPENDENCE (the type 15) from the copy to each control point (slot 33 of the new node data), in the
    ///    sequence of the control points, at the head of the system dimension list of the ds system, each with slot
    ///    51.
    ///
    /// # Panics
    ///
    /// For a periodic spline, and for the stops of [`Self::write_spline_data`].
    fn ds_copy_spline(&mut self, id: Id<DependeeSolver>, master: Id<GNode>) -> Id<GNode> {
        use super::spline::bits::{CP_G_NODES, CP_N, CP_WEIGHTS, DEGREE, KNOT_VECTOR, RATIONALITY, RIGIDITY};
        let ds = self.ds_system(id);
        let unknown = self.partitions[ds].unknown;
        let source = self.spline(master).clone();
        if source.periodic {
            not_ported("DCM2_dependee_solver::copy_spline of a periodic spline", 0x35_4730);
        }
        let n = source.control_nodes.len();
        let degree = source.curve.degree;
        let knots: Vec<f64> = source.curve.knots[..n + degree + 1].to_vec();
        let weights: Vec<f64> = source.curve.points[..n].iter().map(|p| p[2]).collect();
        let mut nodes: Vec<Option<Id<GNode>>> = Vec::with_capacity(n);
        for i in 0..n {
            let copy = match self.control_point(master, i) {
                Some(cp) => match self.ds_find_copy(id, cp) {
                    Some(c) => c,
                    None => self.ds_copy(id, cp),
                },
                None => {
                    let [x, y, w] = source.curve.points[i];
                    let position = if w > 0.0 {
                        d3u::geom::Vec2::new(x / w, y / w)
                    } else {
                        d3u::geom::Vec2::ZERO
                    };
                    let mut geometry = Geometry::new(GeometryKind::POINT, AppPtr::NULL, true);
                    geometry.cached = Some(GeometryValue::Point { position });
                    geometry.internal = true;
                    let bonds = self.bond_lists.insert(NodeList::new());
                    let point = self.insert_g_node(geometry, bonds);
                    move_to_list(&mut self.g_nodes, &mut self.g_lists, point, Some(unknown), None);
                    self.store_in_cache(point);
                    self.initialise_g_node(ds, point);
                    self.ds_next_identity_class(id, point);
                    point
                }
            };
            nodes.push(Some(copy));
        }
        let mut spline = super::spline::SplineGeometry::new(0);
        spline.curve = source.curve.clone();
        spline.periodic = source.periodic;
        spline.rational = source.rational;
        spline.limits = source.limits;
        spline.previous = source.previous.clone();
        spline.inter = source.inter.clone();
        spline.computed = source.computed.clone();
        let mut geometry = Geometry::new(GeometryKind::SPLINE, AppPtr::NULL, true);
        geometry.spline = Some(Box::new(spline));
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let copy = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, copy, Some(unknown), None);
        self.g_nodes[copy].ds_master = Some(master);
        let mask = RIGIDITY | RATIONALITY | DEGREE | KNOT_VECTOR | CP_N | CP_G_NODES | CP_WEIGHTS;
        let data = super::spline::SplineInput {
            mask,
            given: KNOT_VECTOR | CP_G_NODES | CP_WEIGHTS,
            rigidity: 3,
            rationality: i32::from(source.rational),
            degree: i32::try_from(degree).expect("a degree of less than 2^31"),
            cp_n: i32::try_from(n).expect("fewer than 2^31 control points"),
            knots: &knots,
            cp_g_nodes: &nodes,
            cp_weights: &weights,
            ..super::spline::SplineInput::default()
        };
        self.write_spline_data(copy, &data, super::spline_replace::DataChange::Add);
        self.store_in_cache(copy);
        let list = self.partitions[ds].system_dimensions;
        for i in 0..n {
            let cp = self
                .control_point(copy, i)
                .expect("each control point of the copy has a g node");
            let d = self.make_constraint(copy, cp, ConstraintKind::DEPENDENCE, list);
            self.initialise_new_d_node(d);
        }
        copy
    }

    /// `DCM2_g_node::ds_update()` (0x350e30) of the copy `copy`. A copy that is not a regenerated parametric:
    /// `DCM2_gm_make_identical(copy, original, true, false)` ([`Self::ds_make_identical`]), and for a line
    /// `then_translate(q − p, false)` with p and q the base points of the copy and of the original (slot 51). A
    /// regenerated parametric goes to [`Self::ds_update_regenerated`]. O(1), O(n + b) for a spline.
    pub(super) fn ds_update(&mut self, copy: Id<GNode>) {
        let master = self.g_nodes[copy].ds_master.expect("a copy has its original");
        if self.a_regenerated_parametric(copy, false) {
            self.ds_update_regenerated(copy, master);
            return;
        }
        self.ds_make_identical(copy, master);
        if self.geometry(copy).kind == GeometryKind::LINE {
            let view = self.bond_globals().view;
            let p = self.bond_geometry(copy).line_base_point(&view);
            let q = self.bond_geometry(master).line_base_point(&view);
            let state = self.globals.apply_state;
            self.geometry_mut(copy).slots.slots[state.slot()].then_translate(q - p);
        }
    }

    /// The regenerated parametric path of `DCM2_g_node::ds_update()` (0x350e30) of the copy `copy` of `master`.
    /// O(n + b) in the control points and the bonds.
    ///
    /// 1. Slot 175 of the geometry with `true`: the refresh of an internal geometry reads nothing.
    /// 2. Each bond of `copy` from the head (all bonds) whose bond or other bond is active: the help parameter of its
    ///    d node on the copy, if it has one, gets `set_value` (slot 30) of `parameter(true)` in the limits of slot 66
    ///    (more than hi gives hi, else `maxsd(lo, t)`).
    /// 3. A spline: each control point i gets the control point i of the curve of `master` (slot 142 with
    ///    `(i, false, true)`) in the curve of the copy (slot 145), and its g node moves by the translation from its
    ///    position (slot 50) to that point (slot 38, `apply_transform(T, false)`). Then the knots (slot 144 of
    ///    `master`, `update_knot_vector`) and the weights (slot 143, `spline_update_weights`) of `master`.
    ///
    /// # Panics
    ///
    /// For a periodic curve (`DCM2_g_misc::map_to_period`), for a conic (the second loop of the function), for a
    /// parametric curve, and for weights that differ from the weights of the copy (`spline_update_weights` has no
    /// port).
    fn ds_update_regenerated(&mut self, copy: Id<GNode>, master: Id<GNode>) {
        const ADDRESS: u32 = 0x35_0e30;
        let kind = self.geometry(copy).kind.0;
        if kind != 5 {
            not_ported(
                "DCM2_g_node::ds_update of a regenerated parametric copy that is not a spline",
                ADDRESS,
            );
        }
        let limits = self.curve_limits(copy);
        let state = self.globals.apply_state;
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[copy].bonds) {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if self.bonds[h].passive && self.bonds[pair].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            let Some(end) = self.d_nodes[d].bonds.iter().position(|&b| self.bonds[b].g_node == copy) else {
                continue;
            };
            let Some(e) = self.d_nodes[d].data.parameters[end].as_mut() else {
                continue;
            };
            if !limits.limited {
                not_ported(
                    "DCM2_g_node::ds_update of a periodic copy (DCM2_g_misc::map_to_period)",
                    ADDRESS,
                );
            }
            let t = e.help.parameter(state, true);
            let t = if t > limits.hi {
                limits.hi
            } else {
                crate::branch::maxsd(limits.lo, t)
            };
            e.help.set_value(state, t);
        }
        let source = self.spline(master).curve.clone();
        let n = self.spline(copy).control_nodes.len();
        for i in 0..n {
            let cp = self.control_point(copy, i);
            let [x, y, w] = source.points[i];
            let v = if w > 0.0 {
                d3u::geom::Vec2::new(x / w, y / w)
            } else {
                d3u::geom::Vec2::ZERO
            };
            // `spline_control_point(i, false, true)` (0x5db040) applies the transform of `master` in a state that is
            // not 0 (`DCM2_geometry::apply_transform_to`): a member spline of a moved set gives its moved points.
            let v = if state.0 != 0 {
                let view = self.bond_globals().view;
                self.bond_geometry(master).apply_transform_to(v, &view)
            } else {
                v
            };
            self.spline_update_control_point(copy, i, [v.x, v.y]);
            if let Some(cp) = cp {
                let view = self.bond_globals().view;
                let p = self.bond_geometry(cp).value(&view);
                let mut t = crate::model::transform::Transform2d::IDENTITY;
                t.then_translate(v - p);
                self.gm_transform(cp, &t);
            }
        }
        let order = self.spline(copy).curve.degree + 1;
        let knots = source.knots[..n + order].to_vec();
        let weights: Vec<f64> = source.points[..n].iter().map(|p| p[2]).collect();
        let curve = &mut self.spline_mut(copy).curve;
        if curve
            .points
            .iter()
            .zip(&weights)
            .any(|(p, &w)| p[2].to_bits() != w.to_bits())
        {
            not_ported(
                "spline_update_weights of a copy with other weights in DCM2_g_node::ds_update",
                ADDRESS,
            );
        }
        curve.knots[..n + order].copy_from_slice(&knots);
    }

    /// `DCM2_dependee_solver::constrain_to_edges(copy, flag)` (0x3561a0): for each identical of the original of the
    /// copy `copy` (`stack_all_identicals`, active and passive bonds, from the top of the stack), the first copy of
    /// that node in the unknown list of the ds system, if it is not `copy`, has `flag`, and has a different identity
    /// class (or a class of 0 or less), gets an IDENTICAL (`make_constraint(8)`) from `copy` in the system dimension
    /// list. O(i·n) in the identicals and the copies.
    fn ds_constrain_to_edges(&mut self, id: Id<DependeeSolver>, copy: Id<GNode>, flag: &HashSet<Id<GNode>>) {
        let ds = self.ds_system(id);
        let list = self.partitions[ds].system_dimensions;
        let master = self.g_nodes[copy].ds_master.expect("a copy has its original");
        for x in self.stack_all_identicals(master).into_iter().rev() {
            let Some(other) = self.ds_find_copy(id, x) else {
                continue;
            };
            if other == copy || !flag.contains(&other) {
                continue;
            }
            let class = self.g_nodes[other].identity_class;
            if class <= 0 || class != self.g_nodes[copy].identity_class {
                self.make_constraint(copy, other, ConstraintKind::IDENTICAL, list);
            }
        }
    }

    /// `DCM2_g_node::stack_all_identicals(stack)` (0x5fc4c0): `DCM2_g_node_util::stack_identicals(g, flag, stack,
    /// null, true, true, false, false)` (0x606310). The walk pushes `g`, then goes depth first through each node that
    /// an identity d node (bit 0 of +296) connects, over the active and the passive bonds. The result is in the
    /// sequence of the pushes. O(n + b) in the identicals.
    pub(crate) fn stack_all_identicals(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        let mut flagged = HashSet::new();
        self.stack_all_identicals_from(g, &mut flagged, &mut stack);
        stack
    }

    /// The recursion of [`Self::stack_all_identicals`]. O(n + b).
    fn stack_all_identicals_from(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        stack.push(g);
        flagged.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.other_node(h);
            if !flagged.contains(&other) {
                self.stack_all_identicals_from(other, flagged, stack);
            }
        }
    }

    /// `DCM2_dependee_solver::make_coincident(curve copy, point copy, bond)` (0x358c10): the COINCIDENT between the
    /// two copies for the original bond `h` (on the curve), in the system dimension list of the ds system. O(1).
    ///
    /// With no help point of the original d node on the geometry of the curve (slot 16 of the dimension data), and a
    /// root curve that is not an ellipse, `make_constraint(6)` from the curve copy. Then slot 51 (`initialise(0, 1,
    /// 0)`) runs a second time.
    ///
    /// # Panics
    ///
    /// For an ellipse with no help point (a help point at the parameter of `DCM2_ellipse_near_point`). A help point of
    /// the original COINCIDENT on the curve goes to [`Self::ds_make_coincident_with_help`].
    fn ds_make_coincident(&mut self, id: Id<DependeeSolver>, curve: Id<GNode>, point: Id<GNode>, h: Id<Bond>) {
        let ds = self.ds_system(id);
        let master_d = self.bonds[h].d_node;
        let master_curve = self.g_nodes[curve].ds_master.expect("a copy has its original");
        if self.d_help_point_on(master_d, master_curve) {
            self.ds_make_coincident_with_help(id, curve, point, master_d, master_curve);
            return;
        }
        let root = self.offset_root(curve);
        if self.geometry(root).kind == GeometryKind::ELLIPSE {
            not_ported(
                "DCM2_dependee_solver::make_coincident of an ellipse (DCM2_ellipse_near_point)",
                0x35_8c10,
            );
        }
        let list = self.partitions[ds].system_dimensions;
        let d = self.make_constraint(curve, point, ConstraintKind::COINCIDENT, list);
        self.initialise_new_d_node(d);
    }

    /// The help point branch of `make_coincident` (0x358c10): the original COINCIDENT `master_d` has a help point on
    /// the original `master_curve` of the curve copy `curve`. O(1).
    ///
    /// A new help point on the copy (`DCM2_help_point(geometry, false)`) gets the value of the help point of the
    /// original (`new_value`: a help parameter gets `parameter(true)`, a help vector `vector(true)`). A
    /// `DCM2_help_point_dimension` of the type 6 holds it as its help point 1 on the curve. A `DCM2_ds_d_node` of the
    /// type 6 between the curve copy and the point copy (at the head of the system dimension list of the ds system)
    /// gets that dimension and `master_d` at +312 ([`DependeeSolver::d_masters`]). Then slot 39 (`just_constructed`)
    /// and slot 51 (`initialise(0, 1, 0)`).
    fn ds_make_coincident_with_help(
        &mut self,
        id: Id<DependeeSolver>,
        curve: Id<GNode>,
        point: Id<GNode>,
        master_d: Id<DNode>,
        master_curve: Id<GNode>,
    ) {
        let ds = self.ds_system(id);
        let list = self.partitions[ds].system_dimensions;
        let state = self.globals.apply_state;
        let master = &self.d_nodes[master_d];
        let end = master
            .bonds
            .iter()
            .position(|&b| self.bonds[b].g_node == master_curve)
            .expect("the help point is on an end of the d node");
        let parameter = master.data.parameters[end].map(|e| e.help.parameter(state, true));
        let vector = master.data.vectors[end].as_ref().map(|e| e.vector(state, true));
        let d = self.construct_plain_d_node(curve, point, ConstraintKind::COINCIDENT, list);
        let kind = self.geometry(curve).kind;
        let data = &mut self.d_nodes[d].data;
        data.help_points[0] = true;
        if let Some(t) = parameter {
            let mut help = crate::model::help_parameter::HelpParameter::new(false);
            help.base = t;
            let mut end = crate::model::help_parameter::ParameterEnd::new(false);
            end.help = help;
            data.parameters[0] = Some(end);
            data.help_point_source[0] = Some(help);
        } else if let Some(v) = vector {
            let mut source = crate::model::help_vector::VectorEnd::new(kind).expect("a curve with a help vector");
            source.new_vector(v);
            data.vectors[0] = crate::model::help_vector::VectorEnd::new(kind);
            data.vector_source[0] = Some(source);
        }
        self.dependee_solvers[id].d_masters.insert(d, master_d);
        self.just_constructed(d);
        self.initialise_new_d_node(d);
    }

    /// `enquire_help_point(g)` (slot 16 of the dimension data, 0x382d00) of the d node `d` is not null: the type of
    /// `g` is in the mask 0x3C107C, and the end of `d` on `g` has a help parameter or a help vector. O(1).
    pub(super) fn d_help_point_on(&self, d: Id<DNode>, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        let in_mask = u32::try_from(kind).is_ok_and(|k| k <= 21 && 0x3C_107C >> k & 1 != 0);
        if !in_mask {
            return false;
        }
        let data = &self.d_nodes[d].data;
        self.d_nodes[d]
            .bonds
            .iter()
            .position(|&b| self.bonds[b].g_node == g)
            .is_some_and(|end| data.parameters[end].is_some() || data.vectors[end].is_some())
    }

    /// `DCM2_dependee_solver::prune_graph()` (0x352d80) of the solver `id`: for a hub,
    /// [`Self::ds_prune_between_fixed_points`] first. Then for each copy of the unknown list that is not a point,
    /// from the head, its active bonds from the head: a d node between two fixed g nodes is pushed. A COINCIDENT
    /// pushes each later COINCIDENT of the bonds whose other g node has the identity class (more than 0) of its own
    /// other g node. Then each pushed d node gets slot 58 (`prune(14)`), from the top of the stack. O(c·b²).
    fn ds_prune_graph(&mut self, id: Id<DependeeSolver>) {
        let owner = self.dependee_solvers[id].owner;
        if self.geometry(owner).kind == GeometryKind::PGM_LOOP_HUB_NODE {
            self.ds_prune_between_fixed_points(id);
        }
        let ds = self.ds_system(id);
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[ds].unknown) {
            if self.geometry(g).kind == GeometryKind::POINT {
                continue;
            }
            let bonds = self.active_bonds(g);
            let mut stack = Vec::new();
            for (i, &h) in bonds.iter().enumerate() {
                let d = self.bonds[h].d_node;
                if self.between_fixed_ends(d) {
                    stack.push(d);
                    continue;
                }
                if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                    continue;
                }
                let class = self.g_nodes[self.other_node(h)].identity_class;
                for &later in &bonds[i + 1..] {
                    let e = self.bonds[later].d_node;
                    if self.d_nodes[e].kind == ConstraintKind::COINCIDENT
                        && class > 0
                        && class == self.g_nodes[self.other_node(later)].identity_class
                    {
                        stack.push(e);
                    }
                }
            }
            for d in stack.into_iter().rev() {
                self.prune_d_node(d, NodeStatus::Pruned);
            }
        }
    }

    /// `true` if the g nodes of the two bonds of `d` are fixed (+140 is 0). O(1).
    fn between_fixed_ends(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d]
            .bonds
            .iter()
            .all(|&b| self.g_nodes[self.bonds[b].g_node].fixed == FixedState::FIXED)
    }

    /// `DCM2_dependee_solver::prune_between_fixed_points()` (0x352af0) of the solver `id`: for each point copy of the
    /// unknown list, from the head, each d node of its active bonds between two fixed g nodes gets slot 58
    /// (`prune(14)`), from the top of the stack. O(c·b).
    fn ds_prune_between_fixed_points(&mut self, id: Id<DependeeSolver>) {
        let ds = self.ds_system(id);
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[ds].unknown) {
            if self.geometry(g).kind != GeometryKind::POINT {
                continue;
            }
            let stack: Vec<Id<DNode>> = self
                .active_bonds(g)
                .into_iter()
                .map(|h| self.bonds[h].d_node)
                .filter(|&d| self.between_fixed_ends(d))
                .collect();
            for d in stack.into_iter().rev() {
                self.prune_d_node(d, NodeStatus::Pruned);
            }
        }
    }

    /// `DCM2_dependee_solver::resolve_graph()` (0x35a0d0) of the solver `id`: `empty_unknown_list` and
    /// `resolve_best_level_1` until the second gives `false`. Then a subdiagram for each node of the unresolved list.
    /// The result is `true` if the unknown, the unresolved, and the level-1 lists of the ds system are empty. O(n²
    /// log n) in the copies.
    ///
    /// # Panics
    ///
    /// For a node of the unresolved list: the subdiagram of `DCM2_subdiagram::ds_resolve` (0x356a20) has no port.
    fn ds_resolve_graph(&mut self, id: Id<DependeeSolver>) -> bool {
        self.dependee_solvers[id].heap = Some(DsHeap::default());
        loop {
            self.ds_empty_unknown_list(id);
            if !self.ds_resolve_best_level_1(id) {
                break;
            }
        }
        let ds = self.ds_system(id);
        if !self.g_lists[self.partitions[ds].unresolved].is_empty() {
            not_ported(
                "the subdiagram of an unresolved copy in DCM2_dependee_solver::resolve_graph (DCM2_subdiagram::ds_resolve \
                 0x356a20)",
                0x35_a0d0,
            );
        }
        self.dependee_solvers[id].heap = None;
        let (level_1, _) = self.plan_lists(ds);
        let q = &self.partitions[ds];
        self.g_lists[q.unknown].is_empty() && self.g_lists[q.unresolved].is_empty() && self.g_lists[level_1].is_empty()
    }

    /// `DCM2_dependee_solver::empty_unknown_list()` (0x356430) of the solver `id`: each node from the head of the
    /// unknown list of the ds system goes to the head of the unresolved list for the index −1, else into the heap
    /// with its index as the key and to the head of the level-1 list. O(n log n).
    fn ds_empty_unknown_list(&mut self, id: Id<DependeeSolver>) {
        let ds = self.ds_system(id);
        let hub = self.geometry(self.dependee_solvers[id].owner).kind == GeometryKind::PGM_LOOP_HUB_NODE;
        let (level_1, _) = self.plan_lists(ds);
        let unknown = self.partitions[ds].unknown;
        let tol = self.globals.resolutions.relative;
        while let Some(g) = self.g_lists[unknown].head() {
            let (index, _) = self.resolvability_index(g, hub);
            let target = if index == -1 {
                self.partitions[ds].unresolved
            } else {
                let heap = self.dependee_solvers[id]
                    .heap
                    .as_mut()
                    .expect("the heap of resolve_graph");
                let item = heap.items.insert(DsHeapItem {
                    index: -1,
                    node: g,
                    key: f64::from(index),
                });
                heap.heap
                    .insert(&mut heap.items, item, |a, b| sort_criterion(a, b, tol));
                level_1
            };
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
        }
    }

    /// `DCM2_dependee_solver::resolve_best_level_1()` (0x356b10) of the solver `id`. O(b + log n).
    ///
    /// The heap gives its root until the node is in the level-1 list and its index (`(int)(key + 0.5)`) is the
    /// index of the node at this time. An empty heap gives `false`. With no subdiagram flag of the index, each active
    /// bond of the node passifies its pair bond, and the g node of that bond goes to the head of the unknown list.
    /// The root of the offset tree of the node also goes there if it is not the node. Then `resolve_common(R)`.
    ///
    /// # Panics
    ///
    /// For the subdiagram of an index with the flag (50 with an ellipse or a parametric, 0x356b10).
    fn ds_resolve_best_level_1(&mut self, id: Id<DependeeSolver>) -> bool {
        let ds = self.ds_system(id);
        let hub = self.geometry(self.dependee_solvers[id].owner).kind == GeometryKind::PGM_LOOP_HUB_NODE;
        let (level_1, _) = self.plan_lists(ds);
        let tol = self.globals.resolutions.relative;
        let (g, subdiagram) = loop {
            let heap = self.dependee_solvers[id]
                .heap
                .as_mut()
                .expect("the heap of resolve_graph");
            let Some(item) = heap.heap.remove_root(&mut heap.items, |a, b| sort_criterion(a, b, tol)) else {
                return false;
            };
            let DsHeapItem { node, key, .. } = heap.items.remove(item).expect("a heap object");
            if self.g_nodes[node].links.list_field() != Some(level_1) {
                continue;
            }
            // `cvttsd2si` of `key + 0.5`: the keys are whole numbers.
            #[allow(clippy::cast_possible_truncation)]
            let wanted = (key + 0.5) as i32;
            let (index, flag) = self.resolvability_index(node, hub);
            if wanted == index {
                break (node, flag);
            }
        };
        if subdiagram {
            not_ported(
                "the subdiagram of DCM2_dependee_solver::resolve_best_level_1 (an index with the subdiagram flag)",
                0x35_6b10,
            );
        }
        let unknown = self.partitions[ds].unknown;
        for h in self.active_bonds(g) {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            self.passify_bond(pair);
            let other = self.bonds[pair].g_node;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, other, Some(unknown), None);
        }
        let root = self.offset_root(g);
        if root != g {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, root, Some(unknown), None);
        }
        self.chain_resolve_common(ds, g);
        true
    }

    /// `resolvability_index(g, &flag, hub)` (0x3504e0) of a copy: the pair (index, flag). −1 is not resolvable, and
    /// the flag asks for a subdiagram. O(b) in the bonds.
    ///
    /// 1. A node with offsets is −1 unless each node of its offset tree has the status 11.
    /// 2. The active bonds from the head: a dependence d node (the types 15 and 24) whose dependee is `g` gives −1.
    ///    The count n of the other bonds, with the first two of them.
    /// 3. n = 0 gives 0, and a fixed node (+140 is 0) gives −1.
    /// 4. n = 1: a point gives 10 next to a point, else 20. A line or a circle (the types 1, 2, and 12) gives 30, as
    ///    an ellipse root of the offset tree. Each other curve gives 50 with the flag.
    /// 5. n = 2: a line gives 10, a circle 40. A point gives 60 for a hub if the two other g nodes are not points,
    ///    else −1. A parametric (4) that is not regenerated gives −1. Each other curve gives 50 with the flag.
    /// 6. More bonds give −1.
    ///
    /// # Panics
    ///
    /// For a node with offsets: `gather_offset_tree` of a copy has no port.
    fn resolvability_index(&self, g: Id<GNode>, hub: bool) -> (i32, bool) {
        if !self.g_nodes[g].offsets.is_empty() {
            not_ported(
                "gather_offset_tree of a copy with offsets in resolvability_index",
                0x35_04e0,
            );
        }
        let mut others: Vec<Id<Bond>> = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if matches!(self.d_nodes[d].kind.0, 15 | 24) {
                if self.d_dependee(d) == Some(g) {
                    return (-1, false);
                }
                continue;
            }
            others.push(h);
        }
        if others.is_empty() {
            return (0, false);
        }
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return (-1, false);
        }
        let kind = self.geometry(g).kind.0;
        let first = self.other_node(others[0]);
        let is_point = |x: Id<GNode>| self.geometry(x).kind == GeometryKind::POINT;
        match others.len() {
            1 => match kind {
                0 => (if is_point(first) { 10 } else { 20 }, false),
                1 | 2 | 12 => (30, false),
                _ if self.geometry(self.offset_root(g)).kind == GeometryKind::ELLIPSE => (30, false),
                _ => (50, true),
            },
            2 => match kind {
                1 => (10, false),
                2 | 12 => (40, false),
                0 => {
                    let second = self.other_node(others[1]);
                    if hub && !is_point(first) && !is_point(second) {
                        (60, false)
                    } else {
                        (-1, false)
                    }
                }
                4 if !self.a_regenerated_parametric(g, false) => (-1, false),
                _ => (50, true),
            },
            _ => (-1, false),
        }
    }

    /// `DCM2_dependee_solver::find_substitute(g, false)` (0x356340): the first copy of the g node list of the solver
    /// `id` (+16), from the head, whose original has the split original (slot 62) of `g`, else `g`. O(n) in the
    /// copies.
    #[must_use]
    pub fn ds_find_substitute(&self, id: Id<DependeeSolver>, g: Id<GNode>) -> Id<GNode> {
        self.ds_find_substitute_in(self.dependee_solvers[id].nodes, g)
    }

    /// The search of `find_substitute` (0x356340) in the list `list`: the g node list of the solver (+16) for the
    /// argument `false`, the unknown list of the ds system for `true`. O(n) in the copies.
    fn ds_find_substitute_in(&self, list: Id<NodeList<GNode>>, g: Id<GNode>) -> Id<GNode> {
        let wanted = self.split_original(g);
        nodes_of(&self.g_nodes, &self.g_lists, list)
            .into_iter()
            .find(|&c| {
                self.g_nodes[c]
                    .ds_master
                    .is_some_and(|m| self.split_original(m) == wanted)
            })
            .unwrap_or(g)
    }

    /// `DCM2_g_node_util::found_dependence_loop(g)` (0x60da30): [`Self::found_dependence_loop`] with a new flag.
    /// O(n·b).
    pub(crate) fn found_dependence_loop_from(&self, g: Id<GNode>) -> bool {
        self.found_dependence_loop(g, &mut Vec::new())
    }
}
