//! The depths of the localised modes 4 and 5 (`DCM_LOCALISED_SOLVE`, task K.5): the depth root seeds
//! (`DCM2_depth_root_seed_list` at +2640 and its seed classes), `collect_depth_seeds` (0x6398e0),
//! `set_depths_for_localised_solving` (0x637930), and `DCM2_graph_depth_propagation` (0x60f0a0 thru 0x610960).
//!
//! # The path of the original
//!
//! In the modes 4 and 5, `set_depths` (0x63a110) writes no depth. It puts a `DCM2_g_node_seed` of each listed node
//! (or of each node of the model changes of a move) into the seed list, and then calls `collect_depth_seeds`. That
//! function adds a seed for each node and each constraint that can cause motion. Then `prepare_for_resolve`
//! (0x64eaf0) calls `set_depths_for_localised_solving` after the chain finder:
//!
//! 1. `stack_unique_roots(true)` (0x35c1b0) gives the roots: the g nodes of all the seeds, each one time. The first
//!    `DCM2_graph_depth_propagation` from these roots writes the graph depths (g node +448) and their keys (+456).
//! 2. `stack_unique_roots(false)` gives the roots without the seeds of the system constraints. The second
//!    propagation writes the depths (+272) and the keys (+264). Then `adjust_depths_for_construction_freedoms`
//!    (0x62d740) gives the depth 0 to each system node of the unknown list.
//! 3. For a move (the last command 4 or 7), each listed node gets the depth n + 1 + its graph depth.
//!
//! A propagation is a walk in rounds. Each root has a stack. In the round k, the walk takes each node of the stack of
//! each root in turn: the node gets the depth k if it has no smaller depth (`graph_depth_propagation`, slot 107),
//! and it collects its neighbours. The neighbours with no depth go onto the stack of the root for the round k + 1.
//! The key of a node is the minimum distance from the roots that give it its depth.
//!
//! `collection_of_partial_resolving_allowed` (0x798520) gives `false` in the port (the manager slot 18 is the base
//! `partial_resolving`), thus the depth manager (+2608) counts no depth.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::e_node::{CfOwner, ENode};
use super::edit::status_slot;
use super::equal_distance::EqualLink;
use super::nodes::{DNode, FixedState, GNode, RNode, VNode};
use super::star::StarKind;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};
use crate::model::view::{ApplyState, ViewModelMode, view_state};

/// Bit 1 of the d node flag word +296: a d node between two fixed geometries (or two members of a set).
const D_BETWEEN_FIXED: u32 = 2;
/// Bit 27 of the g node flag word +488 (bit 3 of the byte +491).
const G_BIT_27: u32 = 0x0800_0000;
/// The s node status that `collect_depth_seeds` and `will_cause_motion` (0x7994e0) test: a node that the change
/// of the command moves.
const STATUS_2: i32 = 2;
/// The s node status 11 that `gather_offset_tree` (0x76aa90) tests for an offset node.
const STATUS_11: i32 = 11;
/// The geometry types (0 thru 21) that `measure_distance` (0x6108e0) measures: 0x3E107F, the types 0 thru 6, 12, and
/// 17 thru 21.
const MEASURED_TYPES: u32 = 0x3E_107F;
/// Option 1000400 (`FLOCALISED_SOLVE_MIN_MOVE_SEEDS`).
const MIN_MOVE_SEEDS: i32 = 1_000_400;
/// Option 1038300 (`DCM2_localised_solving_improvements`).
const LOCALISED_IMPROVEMENTS: i32 = 1_038_300;
/// The constraint type of a PARAMETER_VALUE: slot 125 of such a d node (0x414b10) keeps its caches.
const PARAMETER_VALUE: i32 = 46;

/// A depth root seed of the list +2640. Each class gives its g nodes with slot 27 (`gnode(i)`) for i below slot 26
/// (`n_g_nodes`), and slot 28 (`push_nodes`) pushes them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DepthSeed {
    /// `DCM2_g_node_seed` (vtable 0xdae0c0): one g node (+56)
    Node(Id<GNode>),
    /// `DCM2_d_node_seed` (vtable 0xdadc80): the two ends of a d node
    Dimension(Id<DNode>),
    /// `DCM2_r_node_seed` (vtable 0xdadb70): the owner of the radius bond of an r node
    Radius(Id<RNode>),
    /// `DCM2_e_node_seed` (vtable 0xdadfb0): the g nodes of the terms of an e node
    Equation(Id<ENode>),
    /// `DCM2_star_node_seed` (vtable 0xdadd90): the three ends of a star g node
    Star(Id<GNode>),
    /// `DCM2_curve_length_seed` (vtable 0xdadea0): the graph node of the first bond and the solve object of a curve
    /// length d node
    CurveLength(Id<DNode>),
}

/// A `DCM2_flagged_nodes` stack: a push of a node with the flag does nothing, and a pop takes the last push and
/// removes its flag.
#[derive(Default)]
struct Flagged {
    /// The stack, the last push at the end
    items: Vec<Id<GNode>>,
    /// The nodes with the flag
    flags: HashSet<Id<GNode>>,
}

impl Flagged {
    /// `DCM2_flagged_nodes_base::push` (0x500660): `true` if the node did not have the flag. O(1).
    fn push(&mut self, g: Id<GNode>) -> bool {
        if !self.flags.insert(g) {
            return false;
        }
        self.items.push(g);
        true
    }

    /// `DCM2_flagged_nodes_base::pop` (0x5009b0). O(1).
    fn pop(&mut self) -> Option<Id<GNode>> {
        let g = self.items.pop()?;
        self.flags.remove(&g);
        Some(g)
    }
}

/// The state of a `DCM2_graph_depth_propagation` (0x40 bytes) during the walk of one root.
struct Propagation {
    /// The byte +61: the graph depths (+448, +456) in place of the depths (+272, +264). The constructor with the
    /// stack first (0x60f0a0) writes it.
    graph: bool,
    /// The byte +60: the walks of the bonds, the radius bonds, and the cf nodes read all the nodes of their lists,
    /// also the passive ones. The constructor with the global data first (0x60f0c0) writes it.
    all: bool,
    /// The level +56: the round of the walk, from 1
    level: i32,
    /// The root +40 of the stack that the walk takes
    origin: Id<GNode>,
    /// The flagged nodes +48 that `collect` (0x610960) pushes
    collected: Flagged,
}

/// The test values of the caches of a v node (+232): `satisfied_cached` (bit 1) and `exciting_cached` (bit 3).
#[derive(Clone, Copy)]
struct Caches {
    /// The kept result of slot 126
    satisfied: bool,
    /// The kept result of slot 128, or `None` for a passive v node (slot 125 does not call slot 128)
    exciting: Option<bool>,
}

impl<F: Application> System<F> {
    /// Put a new seed at the head of the seed list +2640 of the partition `p` (`DCM2_node::DCM2_node`, 0x730330,
    /// with no node to insert before). O(n) in the seeds.
    pub fn add_depth_seed(&mut self, p: Id<Partition>, seed: DepthSeed) {
        self.partitions[p].depth_seeds.insert(0, seed);
    }

    /// `DCM2_depth_root_seed_list::replace(old, new)` (0x35c130): the first g node seed from the head (slot 31,
    /// `g_node_seed`, is not null only for a `DCM2_g_node_seed`) whose node is `old` gets `new`. O(n) in the seeds.
    pub fn replace_depth_seed(&mut self, p: Id<Partition>, old: Id<GNode>, new: Id<GNode>) {
        let seeds = &mut self.partitions[p].depth_seeds;
        if let Some(seed) = seeds.iter_mut().find(|s| **s == DepthSeed::Node(old)) {
            *seed = DepthSeed::Node(new);
        }
    }

    /// `DCM2_depth_root_seed_list::erasing(d)` (0x35c340): each `DCM2_d_node_seed` of `d` goes (slot 30, `erasing`,
    /// is `true` only for the d node seed of `d`). The result is `true` if a seed went. O(n) in the seeds.
    pub fn erase_depth_seeds(&mut self, p: Id<Partition>, d: Id<DNode>) -> bool {
        let seeds = &mut self.partitions[p].depth_seeds;
        let before = seeds.len();
        seeds.retain(|s| *s != DepthSeed::Dimension(d));
        seeds.len() != before
    }

    /// `DCM2_v_node::originating_is_system()` (slot 73, 0xb854a0): `system(false)` (slot 129) of the originating v
    /// node (slot 72). O(1).
    ///
    /// - A d node: `DCM2_d_node::originating` (0x3ffd30) gives the originating d node of its equal distance handler
    ///   (+288, the EQUAL_DISTANCE of an internal distance), else the d node. `DCM2_d_node::system` (0x3fe2b0).
    /// - An r node: `original_vn` (0xb85490) gives the r node. `DCM2_r_node::system` (0x93de20).
    /// - An e node: `DCM2_e_node::originating` (0x458260) gives slot 72 of the object +280 of an e node with one,
    ///   else the e node. The e node of an arc length (`create_arc_length_enode`, 0x285fe0) has its arc length d node
    ///   at +280, whose slot 72 is `DCM2_d_node::originating` and slot 129 `DCM2_d_node::system` (measured with `gdb`
    ///   in the vtable of `DCM2_arc_length_d_node`, `matrix` seed 1484, task C.1px). `DCM2_e_node::system`
    ///   (0x458210): the e node is not in the equation list (+184) and not in the list +192, which the port does
    ///   not have.
    fn originating_is_system(&self, v: SeedOwner) -> bool {
        match v {
            SeedOwner::D(d) => {
                let mut o = d;
                while let Some(super::equal_distance::EqualLink::Handler {
                    origin: Some(origin), ..
                }) = self.d_nodes[o].equal
                {
                    o = origin;
                }
                self.d_system(o)
            }
            SeedOwner::R(r) => self.r_system(r),
            SeedOwner::E(e) => {
                if let Some(d) = self.arc_length_of_e(e) {
                    return self.originating_is_system(SeedOwner::D(d));
                }
                let p = self.partition_of_e(e);
                self.e_nodes[e].links.list_field() != self.partitions[p].equations
            }
        }
    }

    /// Slot 72 (`originating`) of the first star d node (+528) of `star`: `DCM2_star_d_node::originating` (0x9caff0)
    /// gives slot 368 (`originating`) of the star g node. O(1) for most stars, O(k) for k equal distance handlers.
    ///
    /// - `DCM2_midpt_star` (0x599210), `DCM2_patt2d_star` (0x7ae6d0), and `DCM2_equal_relative_transform_star`
    ///   (0x94d450) give the d node that made the star. `DCM2_tcl_star` (0xaec800) gives it too, with the base slot
    ///   369 (`ext`).
    /// - `DCM2_symmetry_star` (0xae24a0) and `DCM2_pattern_star` (0x7a5750) give slot 72 of that d node:
    ///   `DCM2_d_node::originating` (0x3ffd30), the originating d node of its equal distance handler.
    ///
    /// Measured with `gdb` in the `api` session 4145 (the `DCM_evaluate_mode` of the step 223): the star seed of a
    /// MIDPOINT star pushes its three nodes in the second propagation, thus the midpoint gets the depth 1.
    fn star_originating(&self, star: Id<GNode>) -> Id<DNode> {
        let data = self.star_data_of(star);
        match data.kind {
            StarKind::Symmetry | StarKind::Pattern => {
                let mut o = data.origin;
                while let Some(EqualLink::Handler {
                    origin: Some(origin), ..
                }) = self.d_nodes[o].equal
                {
                    o = origin;
                }
                o
            }
            _ => data.origin,
        }
    }

    /// Slot 28 of a seed (`push_nodes(flagged, all)`): the g nodes that the seed pushes, in the sequence of the
    /// pushes. With `all` clear, a seed of a d node, an r node, an e node, a star, or a curve length d node whose
    /// slot 73 ([`Self::originating_is_system`]) is `true` pushes nothing. A star seed asks slot 73 of its first star
    /// d node (+528), whose originating d node is the originating d node of the star ([`Self::star_originating`]). These classes skip a node that
    /// `fixed_not_dragged` (0x5e3640) gives. The g node seed (0x35aee0) pushes its node with no test. O(t) in the
    /// terms of an e node.
    ///
    /// # Panics
    ///
    /// For a curve length seed: the solve object of a `DCM2_curve_length_d_node` (slot 305, 0x35af80) is not in the
    /// port (task B.3).
    fn seed_nodes(&self, seed: DepthSeed, all: bool) -> Vec<Id<GNode>> {
        let nodes = match seed {
            DepthSeed::Node(g) => return vec![g],
            DepthSeed::Dimension(d) => {
                if !all && self.originating_is_system(SeedOwner::D(d)) {
                    return Vec::new();
                }
                self.d_ends(d).to_vec()
            }
            DepthSeed::Radius(r) => {
                if !all && self.originating_is_system(SeedOwner::R(r)) {
                    return Vec::new();
                }
                vec![self.radius_bond_owner(r)]
            }
            DepthSeed::Equation(e) => {
                if !all && self.originating_is_system(SeedOwner::E(e)) {
                    return Vec::new();
                }
                self.e_nodes[e].terms.iter().map(|t| t.variable).collect()
            }
            DepthSeed::Star(star) => {
                if !all && self.d_system(self.star_originating(star)) {
                    return Vec::new();
                }
                vec![self.gact_node(star), self.goth_node(star), self.star_third_node(star)]
            }
            DepthSeed::CurveLength(_) => panic!(
                "DCM2_curve_length_seed::push_nodes (0x35b320) with the solve object of a DCM2_curve_length_d_node \
                 comes with task B.3"
            ),
        };
        nodes.into_iter().filter(|&g| !self.fixed_not_dragged(g)).collect()
    }

    /// The roots of a propagation: `DCM2_depth_root_seed_list::stack_unique_roots(gd, stack, all)` (0x35c1b0), then
    /// `DCM2_graph_depth_propagation::init(stack)` (0x60ef60). O(s + n) in the seeds and their nodes.
    ///
    /// `stack_unique_roots` pushes the nodes of each seed from the head of the list into a flagged stack (each node
    /// one time), then pops each one onto the stack: the top of the stack is the first push. `init` pushes the
    /// stack from its top into a flagged stack again, and the pops give the roots. Thus the roots are the nodes in
    /// the opposite sequence of their first pushes.
    fn depth_roots(&self, p: Id<Partition>, all: bool) -> Vec<Id<GNode>> {
        let mut flagged = Flagged::default();
        for &seed in &self.partitions[p].depth_seeds {
            for g in self.seed_nodes(seed, all) {
                flagged.push(g);
            }
        }
        // The pops of `stack_unique_roots` onto the stack: each pop goes to the top.
        let mut stack = std::collections::VecDeque::new();
        while let Some(g) = flagged.pop() {
            stack.push_front(g);
        }
        // `init`: the stack from its top into a new flagged stack, then the pops into the roots array.
        let mut flagged = Flagged::default();
        for g in stack {
            flagged.push(g);
        }
        std::iter::from_fn(|| flagged.pop()).collect()
    }

    /// `DCM2_idimension_system::collect_depth_seeds()` (0x6398e0) of the partition `p`. O(n + c) in the nodes and the
    /// constraints, plus the satisfied tests.
    ///
    /// The function runs in a `DCM2_temp_view_model_mode(6, true)`. The byte +2661 ([`Partition::minimum_move_seeds`])
    /// becomes `true` for the mode 5, or for the mode 4 with option 1000400 off. With the byte:
    ///
    /// 1. Each node of the unknown list with the status 2 gets a g node seed.
    /// 2. The d node (+56) of each f node of the list +208 goes to `collect_roots_from` (0x62e900): a star seed for
    ///    the third star d node of a star, a curve length seed for a CURVE_LENGTH between two fixed p nodes, and a d
    ///    node seed for each other d node that is not between fixed geometries.
    /// 3. Each d node of the dimension list (+104): slot 125 (`set_satisfied_and_exciting_caches`). A d node that is
    ///    not passive and `will_cause_motion` (0x7994e0) goes to `collect_roots_from`.
    /// 4. Each r node of the radius list (+160) in the same way, with an r node seed.
    /// 5. Each e node of the equation list (+184): slot 125, then an e node seed if it will cause motion.
    /// 6. The steps 3 thru 5 for the system lists (+144, +152, +200).
    ///
    /// Without the byte, step 1 does not occur, and a d node or an r node that is not passive and that has a variable
    /// (+128) or is not satisfied (slot 107 with the option 1) gives a seed. An e node gives a seed if it is not
    /// satisfied.
    ///
    /// # Panics
    ///
    /// For the panics of the satisfied tests.
    pub fn collect_depth_seeds(&mut self, p: Id<Partition>) {
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(6), old, false, 0);
        let mode = self.partitions[p].mode;
        let all = mode == 5 || (mode == 4 && !self.globals.options.flag(MIN_MOVE_SEEDS));
        self.partitions[p].minimum_move_seeds = all;
        if all {
            for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
                if self.s_status(g) == STATUS_2 {
                    self.add_depth_seed(p, DepthSeed::Node(g));
                }
            }
        }
        let flips: Vec<Id<DNode>> = self.partitions[p].flips.iter().map(|&f| self.f_nodes[f].d).collect();
        for d in flips {
            self.collect_roots_from(p, d);
        }
        let partition = &self.partitions[p];
        let (dimensions, radii, equations) = (partition.dimensions, partition.radii, partition.equations);
        let (system_dimensions, system_radii, system_equations) = (
            partition.system_dimensions,
            partition.system_radii,
            partition.system_equations,
        );
        for (d_list, r_list, e_list) in [
            (dimensions, radii, equations),
            (system_dimensions, system_radii, system_equations),
        ] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, d_list) {
                if self.d_seed_candidate(d, all) {
                    self.collect_roots_from(p, d);
                }
            }
            if let Some(list) = r_list {
                for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
                    if self.r_seed_candidate(r, all) {
                        self.add_depth_seed(p, DepthSeed::Radius(r));
                    }
                }
            }
            if let Some(list) = e_list {
                for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                    let seed = if all {
                        let caches = self.e_set_caches(e);
                        self.will_cause_motion(SeedOwner::E(e), caches)
                    } else {
                        !self.e_node_satisfied(e)
                    };
                    if seed {
                        self.add_depth_seed(p, DepthSeed::Equation(e));
                    }
                }
            }
        }
        self.globals.apply_state = old;
    }

    /// The test of a d node in [`Self::collect_depth_seeds`]: `true` if it goes to `collect_roots_from`. O(1), plus
    /// the satisfied tests.
    fn d_seed_candidate(&mut self, d: Id<DNode>, all: bool) -> bool {
        let caches = all.then(|| self.d_set_caches(d));
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.bonds[h1].passive && self.bonds[h2].passive {
            return false;
        }
        match caches {
            Some(caches) => self.will_cause_motion(SeedOwner::D(d), caches),
            None => self.v_variable_g(VNode::D(d)).is_some() || !self.d_node_satisfied_option(d, 1),
        }
    }

    /// The test of an r node in [`Self::collect_depth_seeds`]: `true` if it gets an r node seed. O(1), plus the
    /// satisfied tests.
    fn r_seed_candidate(&mut self, r: Id<RNode>, all: bool) -> bool {
        let caches = all.then(|| self.r_set_caches(r));
        if self.radius_bonds[self.r_nodes[r].bond].passive {
            return false;
        }
        match caches {
            Some(caches) => self.will_cause_motion(SeedOwner::R(r), caches),
            None => self.r_nodes[r].variable.is_some() || !self.r_node_satisfied(r),
        }
    }

    /// `collect_roots_from(d, list)` (0x62e900). O(1).
    ///
    /// 1. A star d node (slot 279, `star_node`) gives a star seed only if it is the third star d node (+544).
    /// 2. A CURVE_LENGTH (25) whose first end has two p nodes (`DCM2_g_node::parameter_node` of the two bonds) that
    ///    are fixed (+248 is 0), with a first end that cannot move (slot 94, `unmovable`) clear, gives a curve
    ///    length seed of slot 230 (`curve_length_d_node`).
    /// 3. Each other d node that is not between fixed geometries (bit 1 of +296) gives a d node seed.
    fn collect_roots_from(&mut self, p: Id<Partition>, d: Id<DNode>) {
        if let Some(star) = self.star_of_d(d) {
            if self.star_data_of(star).d_nodes[2] == Some(d) {
                self.add_depth_seed(p, DepthSeed::Star(star));
            }
            return;
        }
        if self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH {
            let [h1, h2] = self.d_nodes[d].bonds;
            let g = self.bonds[h1].g_node;
            let fixed = |s: &Self, h| {
                s.parameter_node_of_bond(g, h)
                    .is_some_and(|q| s.p_nodes.nodes[q].fixed == FixedState::FIXED)
            };
            if fixed(self, h1) && fixed(self, h2) && !self.unmovable(g) {
                self.add_depth_seed(p, DepthSeed::CurveLength(d));
            }
            return;
        }
        if self.d_nodes[d].flags & D_BETWEEN_FIXED == 0 {
            self.add_depth_seed(p, DepthSeed::Dimension(d));
        }
    }

    /// The view model mode of `satisfied_cached` (0x799550): 5 if the last command of the partition (+2800) is 0,
    /// else 6. O(1).
    fn satisfied_view_state(&self, p: Id<Partition>) -> ApplyState {
        let mode = if self.partitions[p].last_command == 0 { 5 } else { 6 };
        view_state(ViewModelMode(mode), self.globals.apply_state, false, 0)
    }

    /// Slot 125 of a d node (`set_satisfied_and_exciting_caches`): `DCM2_d_node::set_satisfied_and_exciting_caches`
    /// (0x414b10) does nothing for a PARAMETER_VALUE (46). Else `DCM2_v_node::set_satisfied_and_exciting_caches`
    /// (0xb857e0): the bits 2 and 4 of +232 go, `satisfied_cached(false)` (slot 126) computes the satisfied cache,
    /// and slot 128 (`exciting_cached`) computes the exciting cache of a d node that is not passive. O(1), plus the
    /// satisfied tests.
    ///
    /// The port keeps the satisfied cache of the d nodes ([`System::satisfied_cache`]), not the exciting cache: only
    /// `will_cause_motion` of the caller reads it.
    pub(crate) fn d_set_satisfied_and_exciting_caches(&mut self, d: Id<DNode>) {
        let _ = self.d_set_caches(d);
    }

    /// The body of [`Self::d_set_satisfied_and_exciting_caches`], with the two caches as its result. O(1), plus the
    /// satisfied tests.
    fn d_set_caches(&mut self, d: Id<DNode>) -> Caches {
        if self.d_nodes[d].kind.0 != PARAMETER_VALUE {
            self.satisfied_cache.remove(&d);
        }
        let satisfied = self.satisfied_cached(d);
        let [h1, h2] = self.d_nodes[d].bonds;
        let exciting = (!(self.bonds[h1].passive && self.bonds[h2].passive)).then(|| {
            let old = self.globals.apply_state;
            self.globals.apply_state = view_state(ViewModelMode(6), old, false, 0);
            let exciting = self.d_exciting(d, satisfied);
            self.globals.apply_state = old;
            exciting
        });
        Caches { satisfied, exciting }
    }

    /// `DCM2_d_node::exciting(false)` (slot 144, 0x402650) with the kept result of `satisfied_cached`. O(1), plus
    /// slot 148.
    ///
    /// A d node with a variable (+128) gives `false`. Slot 168 (`a_high_level_pgm_d_node`) gives `false` for each d
    /// node of the port. Slot 145 ([`Self::non_rigid_value`]) `true` gives `true`. Else a d node that is not satisfied
    /// gives `true`, and a satisfied one gives slot 148 ([`Self::unsatisfied_alignment`]).
    fn d_exciting(&mut self, d: Id<DNode>, satisfied: bool) -> bool {
        if self.dimension_has_variable(d) {
            return false;
        }
        if self.non_rigid_value(d) || !satisfied {
            return true;
        }
        self.unsatisfied_alignment(d)
    }

    /// `DCM2_d_node::unsatisfied_alignment()` (slot 148, 0x799890). O(1).
    ///
    /// Only a PARALLEL (4) or a PERPENDICULAR (5) can give `true`. Slot 156 (`effective_value`) that gives `false`
    /// gives `true`. Else with a and b the directions (slot 172 of the geometry, `direction(true, true)`) of the ends
    /// of the first bond and of the pair, the angle is `atan2(a × b, a · b)`, plus 2π if it is less than −1.6. The
    /// result is `true` if the angle differs from the effective value by more than the angular resolution (manager
    /// globals +96).
    fn unsatisfied_alignment(&mut self, d: Id<DNode>) -> bool {
        if !matches!(self.d_nodes[d].kind.0, 4 | 5) {
            return false;
        }
        let (valid, value) = self.d_effective_value_writes(d);
        if !valid {
            return true;
        }
        let [g1, g2] = self.d_ends(d);
        let globals = self.bond_globals();
        let a = self.bond_geometry(g1).direction(&globals.view);
        let b = self.bond_geometry(g2).direction(&globals.view);
        let mut angle = d3u::maths::atan2(a.cross(b), a.dot(b));
        if angle < -1.6 {
            angle += std::f64::consts::TAU;
        }
        (value - angle).abs() > self.globals.resolutions.angular
    }

    /// Slot 125 of an r node (`DCM2_v_node::set_satisfied_and_exciting_caches`, 0xb857e0): the satisfied test (slot
    /// 107 with the option 1, [`Self::r_node_satisfied`]) in the view model mode of `satisfied_cached`, and for an r
    /// node that is not passive the exciting test (slot 144, [`Self::r_exciting`]) in the view model mode 6. O(1),
    /// plus the satisfied tests.
    fn r_set_caches(&mut self, r: Id<RNode>) -> Caches {
        let p = self.partition_of_r(r);
        let old = self.globals.apply_state;
        self.globals.apply_state = self.satisfied_view_state(p);
        let satisfied = self.r_node_satisfied(r);
        self.globals.apply_state = old;
        let exciting = (!self.radius_bonds[self.r_nodes[r].bond].passive).then(|| {
            self.globals.apply_state = view_state(ViewModelMode(6), old, false, 0);
            let exciting = self.r_exciting(r);
            self.globals.apply_state = old;
            exciting
        });
        Caches { satisfied, exciting }
    }

    /// Slot 125 of an e node (`DCM2_v_node::set_satisfied_and_exciting_caches`, 0xb857e0): the satisfied test (slot
    /// 107 with the option 1, [`Self::e_node_satisfied`]) in the view model mode of `satisfied_cached`, and the
    /// exciting test of `exciting_cached` (slot 128, 0xb85720) in a `DCM2_temp_view_model_mode(6, true)`, because an
    /// e node is not passive (slot 106, 0x45be30). O(t) in the terms.
    ///
    /// The exciting test is `DCM2_e_node::exciting(false)` (slot 144, 0x4581a0): a satisfied test (slot 107 with the
    /// option 1) that fails, or no rigid bit (+232 bit 0, [`Self::e_i_am_rigid`]). The satisfied test runs first and
    /// asks the residual of the application. Measured with `gdb` in the api seed 4929: the two satisfied tests of an e
    /// node in `collect_depth_seeds` give two `equation_residual` callbacks. Measured with `gdb` in the ineq session
    /// 89: the satisfied rigid linear inequalities are not exciting, thus they give no depth seed.
    fn e_set_caches(&mut self, e: Id<ENode>) -> Caches {
        let p = self.partition_of_e(e);
        let old = self.globals.apply_state;
        self.globals.apply_state = self.satisfied_view_state(p);
        let satisfied = self.e_node_satisfied(e);
        self.globals.apply_state = view_state(ViewModelMode(6), old, false, 0);
        let exciting = !self.e_node_satisfied(e) || !self.e_i_am_rigid(e);
        self.globals.apply_state = old;
        Caches {
            satisfied,
            exciting: Some(exciting),
        }
    }

    /// `DCM2_v_node::will_cause_motion()` (0x7994e0) with the caches of slot 125. O(1), plus slot 148.
    ///
    /// The status 2 gives `true`. A v node with a variable (+128) gives `false`. An exciting v node or one that is not
    /// satisfied gives `true`. Else slot 148 (`unsatisfied_alignment`): [`Self::unsatisfied_alignment`] for a d node,
    /// and `false` for an r node and an e node (0x287570).
    fn will_cause_motion(&mut self, v: SeedOwner, caches: Caches) -> bool {
        let k = status_slot(self.globals.apply_state.0);
        let (status, variable) = match v {
            SeedOwner::D(d) => (self.d_nodes[d].s_status[k], self.v_variable_g(VNode::D(d)).is_some()),
            SeedOwner::R(r) => (self.r_nodes[r].s_status[k], self.r_nodes[r].variable.is_some()),
            SeedOwner::E(e) => (self.e_nodes[e].s_status[k], false),
        };
        if status == STATUS_2 {
            return true;
        }
        if variable {
            return false;
        }
        if caches.exciting.unwrap_or(false) || !caches.satisfied {
            return true;
        }
        match v {
            SeedOwner::D(d) => self.unsatisfied_alignment(d),
            SeedOwner::R(_) | SeedOwner::E(_) => false,
        }
    }

    /// `DCM2_idimension_system::set_depths_for_localised_solving(list, n, a3)` (0x637930). O(r·(n + b)) in the roots,
    /// the nodes, and the bonds.
    ///
    /// `collection_of_partial_resolving_allowed` is `false`, thus the two propagations of the module documentation
    /// run: the graph depths from the roots of all the seeds, then the depths from the roots without the system
    /// seeds, and `adjust_depths_for_construction_freedoms` (0x62d740) on the unknown list. With `a3` (a move), each
    /// listed node gets `set_graph_depth(n + g)` (0x60ef40) and the depth n + g, with n the node count of the unknown
    /// list plus 1 and g its graph depth.
    ///
    /// # Panics
    ///
    /// For the panics of the propagations.
    pub fn set_depths_for_localised_solving(&mut self, p: Id<Partition>, list: &[Id<GNode>], a3: bool) {
        let roots = self.depth_roots(p, true);
        self.graph_depth_propagation(&roots, true);
        let roots = self.depth_roots(p, false);
        self.graph_depth_propagation(&roots, false);
        let unknown = self.partitions[p].unknown;
        self.adjust_depths_for_construction_freedoms(unknown);
        if a3 {
            let n = i32::try_from(nodes_of(&self.g_nodes, &self.g_lists, unknown).len())
                .expect("the node count fits in an int")
                + 1;
            for &g in list {
                let depth = n + self.g_nodes[g].graph_depth;
                self.g_nodes[g].graph_depth = depth;
                self.add_graph_depth(g);
                self.g_nodes[g].depth = depth;
            }
        }
    }

    /// `adjust_depths_for_construction_freedoms(list)` (0x62d740): the walk of the list from the head, with the member
    /// list of a set (slot 26) first. A node with a depth more than 0 that is a system node (slot 55 with `false`,
    /// [`Self::system_node`]) gets the depth 0 and the key 0.0. The original also tests bit 0 of the byte +472 (an
    /// equally local pair, which the port does not have). O(n).
    fn adjust_depths_for_construction_freedoms(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(set) = self.g_nodes[g].app_set.as_ref() {
                let members = set.members;
                self.adjust_depths_for_construction_freedoms(members);
            }
            if self.g_nodes[g].depth > 0 && self.system_node(g) {
                let node = &mut self.g_nodes[g];
                (node.depth, node.heap_key) = (0, 0.0);
            }
        }
    }

    /// `DCM2_idimension_system::add_depth(g)` (0x35c020): the depth manager counts the graph depth of `g` if its byte
    /// +24 is set and the depth is 1 thru its count (+20). O(1).
    pub(crate) fn add_graph_depth(&mut self, g: Id<GNode>) {
        let depth = self.g_nodes[g].graph_depth;
        let p = self.partition_of(g);
        let manager = &mut self.partitions[p].plan.depth_manager;
        if depth > 0 && manager.byte_24 && manager.count >= depth {
            let k = usize::try_from(depth).expect("a positive depth");
            manager.depths[k] += 1;
        }
    }

    /// `DCM2_graph_depth_propagation(roots)` and `go()` (0x60f2a0), with the graph depths (`graph`) or the depths.
    /// O(r·(n + b)) in the roots, the nodes, and the bonds.
    ///
    /// Each root starts on its own stack, and the level +56 starts at 1. In each round, for each root in the sequence
    /// of the roots: the root becomes the origin +40, and each node of its stack, from the top, gets the round flag
    /// and slot 107 (`graph_depth_propagation`, [`Self::node_propagation`]). Then each collected node with no depth
    /// (less than 0), from the last collect, goes onto the stack of the root. The level increases after each round.
    /// The walk stops after a round in which no stack had a node.
    ///
    /// # Panics
    ///
    /// For option 1038300 with the typed value 3 or 15 in the second propagation: `stack_all_identicals` (0x5fc4c0)
    /// of a collected node comes with task K.5. Also for the panics of [`Self::node_propagation`].
    fn graph_depth_propagation(&mut self, roots: &[Id<GNode>], graph: bool) {
        let mut stacks: Vec<Vec<Id<GNode>>> = roots.iter().map(|&r| vec![r]).collect();
        let mut level = 1;
        loop {
            let mut round = HashSet::new();
            let mut any = false;
            for (i, &origin) in roots.iter().enumerate() {
                let mut prop = Propagation {
                    graph,
                    all: !graph,
                    level,
                    origin,
                    collected: Flagged::default(),
                };
                while let Some(x) = stacks[i].pop() {
                    any |= round.insert(x);
                    self.node_propagation(x, &mut prop);
                }
                while let Some(x) = prop.collected.pop() {
                    let depth = if graph {
                        self.g_nodes[x].graph_depth
                    } else {
                        self.g_nodes[x].depth
                    };
                    if depth >= 0 {
                        continue;
                    }
                    let typed = self.globals.options.get(LOCALISED_IMPROVEMENTS);
                    assert!(
                        graph || !matches!(typed, 3 | 15),
                        "stack_all_identicals (0x5fc4c0) of DCM2_graph_depth_propagation::go with option 1038300 \
                         at {typed} comes with task K.5"
                    );
                    stacks[i].push(x);
                }
            }
            level += 1;
            if !any {
                return;
            }
        }
    }

    /// Slot 107 of a node (`graph_depth_propagation(prop)`): `DCM2_set_g_node` (0x610640) for a set,
    /// `DCM2_equal_size` (0x6103c0) for an equal size, `DCM2_radius_freedom` (0x610530) for a radius freedom, and
    /// `DCM2_g_node` (0x60fe80) for each other node. O(b) in the bonds and the neighbours.
    fn node_propagation(&mut self, g: Id<GNode>, prop: &mut Propagation) {
        if self.is_app_set(g) {
            self.set_propagation(g, prop);
        } else if self.g_nodes[g].equal_size.is_some() {
            self.equal_size_propagation(g, prop);
        } else if self.is_radius_freedom(g) {
            self.radius_freedom_propagation(g, prop);
        } else {
            self.g_propagation(g, prop);
        }
    }

    /// The depth of the propagation: `DCM2_graph_depth_propagation::depth` (0x60f1c0). O(1).
    fn prop_depth(&self, g: Id<GNode>, prop: &Propagation) -> i32 {
        if prop.graph {
            self.g_nodes[g].graph_depth
        } else {
            self.g_nodes[g].depth
        }
    }

    /// `set_depth` of the propagation (0x60f160): the graph depth with `add_depth`, or the depth. O(1).
    fn set_prop_depth(&mut self, g: Id<GNode>, prop: &Propagation) {
        if prop.graph {
            self.g_nodes[g].graph_depth = prop.level;
            self.add_graph_depth(g);
        } else {
            self.g_nodes[g].depth = prop.level;
        }
    }

    /// The key of the propagation: `depth_distance` (0x60f1e0). O(1).
    fn prop_key(&self, g: Id<GNode>, prop: &Propagation) -> f64 {
        if prop.graph {
            self.g_nodes[g].graph_key
        } else {
            self.g_nodes[g].heap_key
        }
    }

    /// `set_depth_distance` of the propagation (0x60f1a0). O(1).
    fn set_prop_key(&mut self, g: Id<GNode>, prop: &Propagation, key: f64) {
        if prop.graph {
            self.g_nodes[g].graph_key = key;
        } else {
            self.g_nodes[g].heap_key = key;
        }
    }

    /// `DCM2_graph_depth_propagation::measure_distance(g)` (0x6108e0): `DCM2_dm_measured_value(0, &m, g, origin)`
    /// if the types of `g` and of the origin are in 0x3E107F (the types 0 thru 21), and `g` is not the origin. Else,
    /// and for a false result, 0.0. O(1), and O(k) for the projections of an ellipse.
    fn measure_distance(&self, g: Id<GNode>, prop: &Propagation) -> f64 {
        let measured = |x: Id<GNode>| {
            u32::try_from(self.geometry(x).kind.0).is_ok_and(|t| t <= 21 && (MEASURED_TYPES >> t) & 1 != 0)
        };
        if !measured(g) || !measured(prop.origin) || g == prop.origin {
            return 0.0;
        }
        // The local m starts at 0.0, thus a measure with no write gives 0.0.
        self.depth_distance(g, prop.origin).unwrap_or(0.0)
    }

    /// `fixed(g)` of the propagation (0x60f8f0): slot 95 (`unmovable_without_dragged`) and no bit 27 of +488. O(1),
    /// or O(m) for a set.
    fn prop_fixed(&self, g: Id<GNode>) -> bool {
        self.unmovable_without_dragged(g) && self.g_nodes[g].flags & G_BIT_27 == 0
    }

    /// `DCM2_g_node::graph_depth_propagation(prop)` (0x60fe80). O(b) in the bonds and the neighbours.
    ///
    /// 1. A node with a depth (not −1) less than the level does nothing.
    /// 2. A node with the depth of the level keeps the smaller key: the key and `measure_distance` (when the byte +32
    ///    is set, always in the port).
    /// 3. Else the node gets the depth of the level and the key `measure_distance`.
    /// 4. If the node can move ([`Self::prop_fixed`] is `false`), is the origin, or has the origin as its graph node:
    ///    the walks of the bonds, the radius bonds, and the cf nodes, then the set (`my_set(false)`) and, for a set
    ///    that can move, its other members. Then the offsets of the list +192, the offset base of an offset node or
    ///    else the nodes of `gather_offset_tree(stack, false, false)` (0x76aa90) from the top of the stack except the
    ///    node, and the chains (+248).
    /// 5. Else only the set of the node.
    fn g_propagation(&mut self, g: Id<GNode>, prop: &mut Propagation) {
        let depth = self.prop_depth(g, prop);
        if depth != -1 && depth < prop.level {
            return;
        }
        if depth == prop.level {
            let m = self.measure_distance(g, prop);
            if self.prop_key(g, prop) > m {
                self.set_prop_key(g, prop, m);
            }
        } else {
            self.set_prop_depth(g, prop);
            let m = self.measure_distance(g, prop);
            self.set_prop_key(g, prop, m);
        }
        let origin = prop.origin;
        let walks = !self.prop_fixed(g) || g == origin || origin == self.graph_node(g);
        if !walks {
            if let Some(set) = self.my_set(g) {
                prop.collected.push(set);
            }
            return;
        }
        self.h_node_propagation(g, prop);
        self.r_node_propagation(g, prop);
        if self.cf_list(g).iter().any(|&(_, passive)| !passive) {
            self.cf_node_propagation(g, prop);
        }
        if let Some(set) = self.my_set(g) {
            prop.collected.push(set);
            if !self.prop_fixed(set) {
                for m in self.set_members(set) {
                    if m != g {
                        prop.collected.push(m);
                    }
                }
            }
        }
        for o in self.g_nodes[g].offsets.clone() {
            prop.collected.push(o);
        }
        if let Some(base) = self.g_nodes[g].offset_parent {
            prop.collected.push(base);
        } else {
            let mut tree = Vec::new();
            self.gather_offset_tree(g, &mut tree);
            for x in tree.into_iter().rev() {
                if x != g {
                    prop.collected.push(x);
                }
            }
        }
        for c in self.g_nodes[g].chains.clone() {
            prop.collected.push(c);
        }
    }

    /// `DCM2_g_node::gather_offset_tree(stack, false, false)` (0x76aa90): the trees of the offsets of the list +192
    /// first, then the node, unless it is an offset node (slot 12 of the node data) with the status 11. `tree` holds
    /// the pushes in their sequence: the top of the stack is the last item. O(n) in the tree.
    fn gather_offset_tree(&self, g: Id<GNode>, tree: &mut Vec<Id<GNode>>) {
        for &o in &self.g_nodes[g].offsets {
            self.gather_offset_tree(o, tree);
        }
        if self.g_nodes[g].offset_parent.is_none() || self.s_status(g) != STATUS_11 {
            tree.push(g);
        }
    }

    /// The bonds that a walk of the propagation reads: all the bonds of the list for the byte +60, else the first
    /// `n` (the active count +16). O(b).
    fn walked_bonds(&self, g: Id<GNode>, prop: &Propagation) -> Vec<Id<super::nodes::Bond>> {
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        if prop.all {
            return bonds;
        }
        let n = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        bonds.into_iter().take(n).collect()
    }

    /// `DCM2_g_node::h_node_graph_depth_propagation(prop)` (0x60fa00). O(b) in the bonds.
    ///
    /// For each bond of [`Self::walked_bonds`], after an abort test (an abort ends the walk), the d node d. A d node
    /// between fixed geometries (bit 1 of +296) does nothing. Else the collects:
    ///
    /// 1. The third node (slot 172) and, with it, the fourth node (slot 173): [`DNode::extra`].
    /// 2. The variable of d (+128, `variable_g`).
    /// 3. The equal size (slot 77, [`Self::equal_size_of_d`]).
    /// 4. The other two nodes of a star d node (slot 324, `DCM2_star_d_node::other_two_nodes`, 0x9cd...).
    /// 5. The g node of the pair bond (+64).
    /// 6. For a renormalise d node (slot 162, `renormalise_partner`): the end of the partner on the side of this node.
    /// 7. The p node of the pair bond on its graph node (`parameter_node`): a p node with terms (+136) collects the
    ///    other ends of the d nodes of the p nodes of the terms.
    ///
    /// # Panics
    ///
    /// For a CURVE_LENGTH d node (slot 230 `curve_length_d_node` and its solve object, task B.3), for a
    /// `DCM2_external_equal_d_node` (its slots 172 and 173, task B.4), and for a p node with terms (task K.5).
    fn h_node_propagation(&mut self, g: Id<GNode>, prop: &mut Propagation) {
        for h in self.walked_bonds(g, prop) {
            if self.user_abort(false) {
                return;
            }
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if node.flags & D_BETWEEN_FIXED != 0 {
                continue;
            }
            assert!(
                !self.is_external_equal_d(d),
                "the third and the fourth node of a DCM2_external_equal_d_node (0x61f210 and 0x61f270) in \
                 h_node_graph_depth_propagation (0x60fa00) come with task B.4"
            );
            if let Some(third) = node.extra[0] {
                prop.collected.push(third);
                if let Some(fourth) = node.extra[1] {
                    prop.collected.push(fourth);
                }
            }
            if let Some(v) = self.v_variable_g(VNode::D(d)) {
                prop.collected.push(v);
            }
            if let Some(size) = self.equal_size_of_d(d) {
                prop.collected.push(size);
            }
            assert!(
                self.d_nodes[d].kind != ConstraintKind::CURVE_LENGTH,
                "the solve object of a DCM2_curve_length_d_node (slots 230 and 305) in h_node_graph_depth_propagation \
                 (0x60fa00) comes with task B.3"
            );
            if let Some(star) = self.star_of_d(d) {
                let (a, b) = self.other_two_nodes(star, d);
                prop.collected.push(a);
                prop.collected.push(b);
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            prop.collected.push(self.bonds[pair].g_node);
            if let Some(partner) = self.split_nodes.renormalised.get(&d).map(|r| r.partner) {
                let [e1, e2] = self.d_ends(partner);
                prop.collected.push(if g == self.d_ends(d)[0] { e1 } else { e2 });
            }
            let other = self.graph_node(self.bonds[pair].g_node);
            let p_node = self.parameter_node_of_bond(other, pair);
            assert!(
                p_node.is_none_or(|q| self.p_nodes.nodes[q].terms.is_empty()),
                "the terms of a p node in h_node_graph_depth_propagation (0x60fa00) come with task K.5"
            );
        }
    }

    /// `DCM2_star_d_node::other_two_nodes(&a, &b)` (0x9c...): with the star s of the d node and the end g of its
    /// first bond, the gact and the goth node of s if g is the end of the third star d node (+544). Else
    /// `DCM2_star_node::partner(g)` and the end of the third star d node. O(1).
    ///
    /// # Panics
    ///
    /// If `partner` gives null.
    pub(super) fn other_two_nodes(&self, star: Id<GNode>, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let g = self.d_ends(d)[0];
        let third = self.star_third_node(star);
        if third == g {
            return (self.gact_node(star), self.goth_node(star));
        }
        let partner = self
            .star_partner_of(star, g)
            .expect("DCM2_star_node::partner (0x9ccee0) of an end of a star d node");
        (partner, third)
    }

    /// `DCM2_g_node::r_node_graph_depth_propagation(prop)` (0x60fdb0): for each radius bond of the list +176 (all
    /// for the byte +60, else the active count), the variable of its r node (`variable_g`) and the radius freedom
    /// (slot 163). O(r).
    fn r_node_propagation(&mut self, g: Id<GNode>, prop: &mut Propagation) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let all = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list);
        let n = if prop.all {
            all.len()
        } else {
            usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0)
        };
        for hr in all.into_iter().take(n) {
            let r = self.radius_bonds[hr].r_node;
            if let Some(v) = self.v_variable_g(VNode::R(r)) {
                prop.collected.push(v);
            }
            if let Some(freedom) = self.r_radius_freedom(r) {
                prop.collected.push(freedom);
            }
        }
    }

    /// `DCM2_g_node::cf_node_graph_depth_propagation(prop)` (0x60eda0): for each cf node of the cf list
    /// ([`Self::cf_list`]; all for the byte +60, else the active ones): the two ends of `replaced_by` (0x4082c0, the
    /// directed d node +272 of a directed DISTANCE) of a d node (slot 65), the owner of the radius bond of an r node
    /// (slot 67), or the g node of each term of an e node (slot 69, the stack +240 from index 0) that is not this
    /// node. O(t) in the terms.
    fn cf_node_propagation(&mut self, g: Id<GNode>, prop: &mut Propagation) {
        let list = self.cf_list(g);
        let n = if prop.all {
            list.len()
        } else {
            list.iter().filter(|&&(_, passive)| !passive).count()
        };
        for (cf, _) in list.into_iter().take(n) {
            match cf {
                CfOwner::D(d) => {
                    let d = self.directed_d_node_of(d).unwrap_or(d);
                    for end in self.d_ends(d) {
                        prop.collected.push(end);
                    }
                }
                CfOwner::R(r) => {
                    prop.collected.push(self.radius_bond_owner(r));
                }
                CfOwner::E(e) => {
                    for index in 0..self.e_nodes[e].terms.len() {
                        let v = self.e_nodes[e].terms[index].variable;
                        if v != g {
                            prop.collected.push(v);
                        }
                    }
                }
            }
        }
    }

    /// `DCM2_set_g_node::graph_depth_propagation(prop)` (0x610640). O(m) in the members.
    ///
    /// A set with a depth (not −1) less than the level does nothing. Else the set gets the depth of the level. A set
    /// that can move ([`Self::prop_fixed`] is `false`) or is the origin collects each member, and its key becomes the
    /// minimum (`fmin`) of 0.0 and `measure_distance` of each member: if the set had no depth, or if the old key is
    /// more than that minimum.
    fn set_propagation(&mut self, set: Id<GNode>, prop: &mut Propagation) {
        let old = self.prop_depth(set, prop);
        if old != -1 && old < prop.level {
            return;
        }
        self.set_prop_depth(set, prop);
        if self.prop_fixed(set) && prop.origin != set {
            return;
        }
        let mut best = 0.0_f64;
        for m in self.set_members(set) {
            prop.collected.push(m);
            best = self.measure_distance(m, prop).min(best);
        }
        if old == -1 || self.prop_key(set, prop) > best {
            self.set_prop_key(set, prop, best);
        }
    }

    /// `DCM2_equal_size::graph_depth_propagation(prop)` (0x6103c0). O(b + h) in the bonds and the hes nodes.
    ///
    /// A size with a depth (not −1) less than the level does nothing. Else the depth of the level and the key 0.0. A
    /// fixed size (+140 is 0) that is not the origin stops. Else the walks of the bonds, the radius bonds, and the cf
    /// nodes, and the two ends of the d node of each hes node (+528): all the hes nodes for the byte +60, else the
    /// active ones, and none if no hes node is active.
    fn equal_size_propagation(&mut self, g: Id<GNode>, prop: &mut Propagation) {
        let old = self.prop_depth(g, prop);
        if old != -1 && prop.level > old {
            return;
        }
        self.set_prop_depth(g, prop);
        self.set_prop_key(g, prop, 0.0);
        if self.g_nodes[g].fixed == FixedState::FIXED && prop.origin != g {
            return;
        }
        self.h_node_propagation(g, prop);
        self.r_node_propagation(g, prop);
        if self.cf_list(g).iter().any(|&(_, passive)| !passive) {
            self.cf_node_propagation(g, prop);
        }
        let size = self.equal_size(g);
        if size.active == 0 {
            return;
        }
        let n = if prop.all { size.hes.len() } else { size.active };
        let hes: Vec<Id<DNode>> = size.hes.iter().take(n).copied().collect();
        for d in hes {
            for end in self.d_ends(d) {
                prop.collected.push(end);
            }
        }
    }

    /// `DCM2_radius_freedom::graph_depth_propagation(prop)` (0x610530). O(h) in the hren nodes.
    ///
    /// The depth and the key as for an equal size. A fixed radius freedom that is not the origin stops. Else the
    /// owner of the radius bond of the r node of each active hren node (+528, from the head) is collected.
    fn radius_freedom_propagation(&mut self, g: Id<GNode>, prop: &mut Propagation) {
        let old = self.prop_depth(g, prop);
        if old != -1 && prop.level > old {
            return;
        }
        self.set_prop_depth(g, prop);
        self.set_prop_key(g, prop, 0.0);
        if self.g_nodes[g].fixed == FixedState::FIXED && prop.origin != g {
            return;
        }
        let active: Vec<Id<RNode>> = self
            .radius_freedom_data(g)
            .hren
            .iter()
            .filter(|x| !x.passive)
            .map(|x| x.r)
            .collect();
        for r in active {
            prop.collected.push(self.radius_bond_owner(r));
        }
    }
}

/// The v node of a seed of a constraint.
#[derive(Clone, Copy)]
enum SeedOwner {
    /// A d node
    D(Id<DNode>),
    /// An r node
    R(Id<RNode>),
    /// An e node
    E(Id<ENode>),
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The model of the scenario `dp1` (`/tmp/dcmgen-dpp/dp1.json` of task C.1ld): the fixed point 0 at (0, 0), the
    /// point 1 at (4, 0) and the point 0 on the line 2 through (0, 0) with the direction (1, 0), the point 3 at (2, 2)
    /// at the distance 2 from the line, and the circle 4 at (8, 3) with the radius 3, tangent to the line and at the
    /// distance 2 from the point 1. Each constraint is satisfied. The partition is in the mode 4 with the drag state
    /// 5, and option 1000400 is on.
    fn dp1() -> (System<TestApp>, Vec<Id<GNode>>, Id<Partition>) {
        let mut app = TestApp::default();
        let shapes = [
            Shape::Point([0.0, 0.0]),
            Shape::Point([4.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([2.0, 2.0]),
            Shape::Circle([8.0, 3.0], 3.0),
        ];
        app.shapes.extend(shapes.iter().enumerate().map(|(i, &s)| (i + 1, s)));
        let dims = [
            (10, DType::Coincident, 0.0, 0, 2),
            (11, DType::Coincident, 0.0, 1, 2),
            (12, DType::Distance, 4.0, 0, 1),
            (13, DType::Distance, 2.0, 3, 2),
            (14, DType::Tangent, 0.0, 4, 2),
            (15, DType::Distance, 2.0, 1, 4),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for &(a, _, _, g1, g2) in &dims {
            s.add_d(AppPtr::from_addr(a), g[g1], g[g2]).expect("a dimension");
        }
        s.fix(g[0]);
        let _ = s.globals.options.set_key(MIN_MOVE_SEEDS, 1, || false);
        let p = s.partition_of(g[0]);
        s.partitions[p].mode = 4;
        s.partitions[p].last_command = 5;
        (s, g, p)
    }

    /// The depths (+272) and the key bits (+264) of the nodes.
    fn depths(s: &System<TestApp>, g: &[Id<GNode>]) -> Vec<(i32, u64)> {
        g.iter()
            .map(|&x| (s.g_nodes[x].depth, s.g_nodes[x].heap_key.to_bits()))
            .collect()
    }

    /// The drag of the point 3 in the mode 4 with option 1000400 on: the only seed is the dragged point, because each
    /// constraint is satisfied. The values are the values of the original at the end of
    /// `set_depths_for_localised_solving` (`gdb` in the scenario `dp1`): the line at the distance 2 gets the depth 2,
    /// the two points on the line and the circle get the depth 3. The fixed point 0 gets its depth, but its walk
    /// does not continue.
    #[test]
    fn a_dragged_point_is_the_root_of_the_depths() {
        let (mut s, g, p) = dp1();
        assert!(s.set_depths(p, &[g[3]]));
        assert!(!s.partitions[p].minimum_move_seeds);
        assert_eq!(s.partitions[p].depth_seeds, [DepthSeed::Node(g[3])]);
        // `set_depths` writes no depth in a localised mode.
        assert!(g.iter().all(|&x| s.g_nodes[x].depth == -1));
        s.set_depths_for_localised_solving(p, &[g[3]], false);
        let sqrt8 = 0x4006_a09e_667f_3bcd;
        let expected = [
            (3, sqrt8),
            (3, sqrt8),
            (2, 0x4000_0000_0000_0000),
            (1, 0),
            (3, 0x4018_54bf_b363_dc38),
        ];
        assert_eq!(depths(&s, &g), expected);
        // The two propagations give the same values: each seed is a seed of an application node.
        let graph: Vec<(i32, u64)> = g
            .iter()
            .map(|&x| (s.g_nodes[x].graph_depth, s.g_nodes[x].graph_key.to_bits()))
            .collect();
        assert_eq!(graph, expected);
    }

    /// With the mode 5 (or option 1000400 off), each free node with the status 2 is a seed. A node that is its own
    /// root has the key 0.0. Measured with `gdb` in `dp1` with option 1000400 off: all the free nodes get the depth
    /// 1, and the fixed point gets 2.
    #[test]
    fn the_nodes_with_the_status_2_are_seeds_in_the_mode_5() {
        let (mut s, g, p) = dp1();
        s.partitions[p].mode = 5;
        for &x in &g[1..] {
            s.g_nodes[x].s_status = [STATUS_2; 3];
        }
        assert!(s.set_depths(p, &[g[3]]));
        assert!(s.partitions[p].minimum_move_seeds);
        s.set_depths_for_localised_solving(p, &[g[3]], false);
        assert_eq!(depths(&s, &g), [(2, 0), (1, 0), (1, 0), (1, 0), (1, 0)]);
    }

    /// The seed list: a new seed goes to the head, `replace` changes the first g node seed of the old node, and
    /// `erasing` removes the d node seeds of the d node. The roots are the nodes in the opposite sequence of their
    /// first pushes, and a fixed node of a d node seed is not a root.
    #[test]
    fn the_seed_list_gives_each_root_one_time() {
        let (mut s, g, p) = dp1();
        let d: Vec<Id<DNode>> = s.d_nodes.iter().map(|(id, _)| id).collect();
        let distance = *d
            .iter()
            .find(|&&x| s.d_nodes[x].app == AppPtr::from_addr(12))
            .expect("the DISTANCE 12");
        s.add_depth_seed(p, DepthSeed::Node(g[1]));
        s.add_depth_seed(p, DepthSeed::Dimension(distance));
        s.add_depth_seed(p, DepthSeed::Node(g[3]));
        // The pushes: g3, then g1 of the DISTANCE (g0 is fixed and not dragged), then g1 again.
        assert_eq!(s.depth_roots(p, true), [g[1], g[3]]);
        s.replace_depth_seed(p, g[1], g[4]);
        assert_eq!(s.depth_roots(p, true), [g[4], g[1], g[3]]);
        assert!(s.erase_depth_seeds(p, distance));
        assert!(!s.erase_depth_seeds(p, distance));
        assert_eq!(s.depth_roots(p, true), [g[4], g[3]]);
    }

    /// The star seed of a MIDPOINT star asks slot 73 of its first star d node, which is a system d node. Its
    /// originating d node is the MIDPOINT (`DCM2_midpt_star::originating`, 0x599210), which is not a system d node.
    /// Thus the seed pushes its three nodes in both propagations. Measured with `gdb` in the `api` session 4145: the
    /// two root stacks of `set_depths_for_localised_solving` have the same 28 nodes, the midpoint among them.
    #[test]
    fn the_star_seed_of_a_midpoint_pushes_its_nodes_without_the_system_seeds() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([4.0, 1.0]));
        s.app.shapes.insert(3, Shape::Point([1.0, 2.0]));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        s.prepare_midpoint_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the midpoint has its star");
        let first = s.star_data_of(star).d_nodes[0].expect("the first star d node");
        assert!(s.d_system(first), "the star d nodes are in the system dimension list");
        assert_eq!(s.star_originating(star), d);
        let p = s.partition_of_d(d);
        s.add_depth_seed(p, DepthSeed::Star(star));
        let mut expected = g.clone();
        expected.reverse();
        assert_eq!(s.depth_roots(p, true), expected);
        assert_eq!(s.depth_roots(p, false), expected);
    }
}
