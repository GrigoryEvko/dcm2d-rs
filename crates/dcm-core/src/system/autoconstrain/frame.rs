//! The frame of the work of one constraint type: `initialise_autoconstraining` (0x2979f0), `autocon_evaluate`
//! (0x2975e0), `init_for_autocon_apply_loop` (0x297130), and `autocon_completed` (0x2974b0).
//!
//! The work of a type keeps its state in the partition fields +2904 thru +3080 of the original. The port keeps them
//! in `AutoconRun`.

use std::collections::BTreeSet;

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;

use super::super::nodes::{DNode, GNode};
use super::super::{Partition, System};
use super::{AUTOCON_MAX_CONSTRAINTS, AUTOCON_V49, Candidate};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_head, move_to_list, nodes_of};
use crate::model::view::ApplyState;

/// The type bits of the sets (the types 7 thru 10).
pub(super) const SET_BITS: u32 = 0x400_0380;

/// The type bits of the nodes that are not geometries.
pub(super) const NOT_GEOMETRY_BITS: u32 = 0xA70_3800;

/// The types of the equivalence classes in `add_geom_to_list` and `initialise_autoconstraining`: CONCENTRIC,
/// PARALLEL, PERPENDICULAR, and EQUAL_RADIUS (the bits of 0x1034).
const CLASS_TYPES: u32 = 0x1034;

/// The state of the work of one type: the partition fields +2904 thru +3080.
pub(crate) struct AutoconRun {
    /// The partition
    pub(crate) p: Id<Partition>,
    /// The constraint type of the work
    pub(crate) d_type: i32,
    /// The six lists of the call, in the order of the API (the partition fields +2968, +2952, +2984, +3000, +3016, and
    /// +3032)
    pub(crate) lists: [Vec<Id<GNode>>; 6],
    /// "autodim_list" (+2904): the nodes that get candidates
    pub(crate) list: Option<Id<NodeList<GNode>>>,
    /// The stack of the candidates (+3048), from the bottom. The last push is the top.
    pub(crate) candidates: Vec<Candidate>,
    /// The heap of the candidates that the apply loop rejected (+3064, `con_heap_sort_fn`)
    pub(crate) rejected: super::apply::RejectedHeap,
    /// The stack of the nodes of the first list (+3072), from the bottom. `None` with no first list.
    pub(crate) first: Option<Vec<Id<GNode>>>,
    /// The array of the identity classes (+3080): for the class k, the nodes of the class that are not the first one
    /// of the class. `None` after `generate_constraints`.
    pub(crate) identicals: Option<Vec<Vec<Id<GNode>>>>,
    /// The d node of the candidate that the apply loop tries (+2944)
    pub(crate) current: Option<Id<DNode>>,
}

impl AutoconRun {
    /// The state at the start of `autoconstrain` (0x2a2050): +3080 is null.
    pub(crate) fn new(p: Id<Partition>, d_type: i32, lists: [Vec<Id<GNode>>; 6]) -> Self {
        Self {
            p,
            d_type,
            lists,
            list: None,
            candidates: Vec::new(),
            rejected: super::apply::RejectedHeap::default(),
            first: None,
            identicals: None,
            current: None,
        }
    }
}

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::initialise_autoconstraining(type, &overdefined, pass)` (0x2979f0). The result is the
    /// result of `autocon_evaluate(true)` and the count of the over-defined constraints. O(n) in the nodes, plus the
    /// evaluate.
    ///
    /// 1. `set_executing(9)`, the new stack of the candidates (+3048), the two heaps (+3056, +3064), +2944 = null.
    ///    With option 10110 on, the jiggler gets `new_jiggle_number(pass + 10)`.
    /// 2. `autocon_evaluate(true)`. A failure gives `false`.
    /// 3. The over-defined constraints of the d lists +104, +144, and +2912 (`count_overdef_constraints`), then
    ///    `re_initialise`.
    /// 4. For each type but EQUAL_DISTANCE: refer to [`Self::autocon_lists`].
    pub(super) fn initialise_autoconstraining(&mut self, run: &mut AutoconRun, pass: i32) -> (bool, i32) {
        let p = run.p;
        self.partitions[p].last_command = 9;
        run.candidates.clear();
        run.rejected = super::apply::RejectedHeap::default();
        run.current = None;
        if self.globals.options.flag(AUTOCON_V49) {
            self.partitions[p].jiggler.new_jiggle_number(pass + 10);
        }
        if !self.autocon_evaluate(p, true) {
            return (false, 0);
        }
        let overdefined = self.autocon_overdefined(p);
        self.re_initialise_partition(p);
        if run.d_type != 13 {
            self.autocon_lists(run);
        }
        (true, overdefined)
    }

    /// The sum of `DCM2_d_node_list::count_overdef_constraints` (0x72e250) of the dimension list (+104), the system
    /// dimension list (+144), and the auto-dimension list (+2912): for each d node that is not between fixed nodes
    /// (bit 2 of +296) and has the internal status 1, 2, or 3, its rows (+248, `n_constraints`). O(n).
    pub(super) fn autocon_overdefined(&self, p: Id<Partition>) -> i32 {
        let q = &self.partitions[p];
        let k = super::super::edit::status_slot(self.globals.apply_state.0);
        let mut count = 0_i32;
        for list in [q.dimensions, q.system_dimensions, q.auto_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let node = &self.d_nodes[d];
                if node.flags & 2 == 0 && matches!(node.s_status[k], 1..=3) {
                    count = count.wrapping_add(node.rows);
                }
            }
        }
        count
    }

    /// The list steps of `initialise_autoconstraining` (0x2979f0) for each type but EQUAL_DISTANCE. O(n) in the nodes.
    ///
    /// 1. The nodes of the first list (+2968) go onto a stack in their order (`put_node_on_stack`, 0x296770: a set
    ///    gives its members, sorted by creation, and a node goes on the stack only one time).
    /// 2. The new lists "autodim_list" (+2904) and "set_list". With a second list (+2952), each of its nodes, else
    ///    each node of the unknown list (from the head), goes to the resolved list (`move_node_to_list`, 0x296530): a
    ///    set goes to "set_list" with a new number (+48), and each member goes to the resolved list with the negative
    ///    number of its set. Then "set_list" goes into the unknown list.
    /// 3. Each node of the third list (+2984), from its end, that is in the resolved list goes to its head. Each node
    ///    of the stack, from the top, goes to the head of its list. With a first list, the new stack +3072.
    /// 4. With option 10100 at 1: each node of the resolved list goes to the end of "autodim_list", and the stack of
    ///    step 1 goes onto +3072 from the bottom. The steps end.
    /// 5. Else the array of the identity classes (+3080) and the walk of [`Self::autocon_add_geometries`].
    fn autocon_lists(&mut self, run: &mut AutoconRun) {
        let p = run.p;
        let lists = run.lists.clone();
        let mut stack = Vec::new();
        let mut flagged = BTreeSet::new();
        for &g in &lists[0] {
            self.put_node_on_stack(g, &mut stack, &mut flagged);
        }
        let list = self.g_lists.insert(NodeList::new());
        self.owner.insert(list, p);
        run.list = Some(list);
        let set_list = self.g_lists.insert(NodeList::new());
        self.owner.insert(set_list, p);
        let (unknown, resolved) = (self.partitions[p].unknown, self.partitions[p].resolved);
        let mut counter = 0;
        if lists[1].is_empty() {
            while let Some(g) = self.g_lists[unknown].head() {
                self.move_node_to_list(g, resolved, set_list, &mut counter);
            }
        } else {
            for &g in &lists[1] {
                self.move_node_to_list(g, resolved, set_list, &mut counter);
            }
        }
        while let Some(g) = self.g_lists[set_list].head() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        }
        self.owner.remove(&set_list);
        self.g_lists.remove(set_list);
        for &g in lists[2].iter().rev() {
            if self.g_nodes[g].links.list_field() == Some(resolved) {
                move_to_head(&mut self.g_nodes, &mut self.g_lists, g);
            }
        }
        if !lists[0].is_empty() {
            for &g in stack.iter().rev() {
                move_to_head(&mut self.g_nodes, &mut self.g_lists, g);
            }
            run.first = Some(Vec::new());
        }
        if self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1 {
            while let Some(g) = self.g_lists[resolved].head() {
                let tail = self.g_lists[list].head();
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(list), tail);
            }
            if !lists[0].is_empty() {
                run.first = Some(stack);
            }
            return;
        }
        self.autocon_add_geometries(run, &stack, !lists[0].is_empty());
    }

    /// The end of `initialise_autoconstraining` (0x2979f0, from the decompiled line 395): the walk of the resolved
    /// list with `add_geom_to_list` (0x296940), and the stack +3072 of the first list. O(n).
    ///
    /// The array +3080 has one entry for each identity class (+2508). Three flag vectors: the identity classes (v143),
    /// the positive (v146) and the negative (v149) equivalence classes, with the size +2512 + +2516 for the types 2,
    /// 4, 5, and 12.
    ///
    /// 1. For CONCENTRIC: each point of the resolved list with a concentric class that a geometry that is not a point
    ///    has goes to a temporary list (each from the head of that list, in the order of the walk).
    /// 2. Each head of the resolved list, then each head of the temporary list, goes to `add_geom_to_list`.
    /// 3. With a first list: the flags go to 0, and each node of the stack of the first list (from the bottom) gets
    ///    the tests of [`Self::autocon_first_node`].
    fn autocon_add_geometries(&mut self, run: &mut AutoconRun, stack: &[Id<GNode>], first: bool) {
        let p = run.p;
        let d_type = run.d_type;
        let identity_count = usize::try_from(self.partitions[p].plan.identity_count).unwrap_or(0);
        let (c1, c2) = self.partitions[p].plan.class_counts;
        let classes = usize::try_from(c1.wrapping_add(c2)).unwrap_or(0);
        let mut flags = ClassFlags {
            identity: vec![false; identity_count],
            positive: vec![false; classes],
            negative: vec![false; classes],
        };
        run.identicals = Some(vec![Vec::new(); identity_count]);
        let (unknown, resolved) = (self.partitions[p].unknown, self.partitions[p].resolved);
        let temporary = self.g_lists.insert(NodeList::new());
        self.owner.insert(temporary, p);
        if d_type == 2 {
            let mut seen = vec![false; classes];
            for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                if self.geometry(g).kind != GeometryKind::POINT {
                    let c = self.g_nodes[g].classes[1];
                    if c > 0 {
                        seen[usize::try_from(c - 1).expect("a class more than 0")] = true;
                    }
                }
            }
            let mut points = Vec::new();
            for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
                if self.geometry(g).kind == GeometryKind::POINT {
                    let c = self.g_nodes[g].classes[1];
                    if c > 0 && seen[usize::try_from(c - 1).expect("a class more than 0")] {
                        points.push(g);
                    }
                }
            }
            for &g in points.iter().rev() {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(temporary), None);
            }
        }
        let list = run.list.expect("the list of the candidates");
        let mut add = |s: &mut Self, g: Id<GNode>, run: &mut AutoconRun| {
            let identicals = run.identicals.as_mut().expect("the array of the identity classes");
            s.add_geom_to_list(d_type, g, list, unknown, &mut flags, identicals);
        };
        while let Some(g) = self.g_lists[resolved].head() {
            add(self, g, run);
        }
        while let Some(g) = self.g_lists[temporary].head() {
            add(self, g, run);
        }
        self.owner.remove(&temporary);
        self.g_lists.remove(temporary);
        if !first {
            return;
        }
        flags.identity.fill(false);
        flags.positive.fill(false);
        flags.negative.fill(false);
        let mut pushed = Vec::new();
        for &g in stack {
            self.autocon_first_node(run, g, &mut flags, &mut pushed);
        }
        run.first = Some(pushed);
    }

    /// One node of the stack of the first list in `initialise_autoconstraining` (0x2979f0, the decompiled lines 599
    /// thru 770). A variable node, a node that is not an application node, a set, and a node with an identity class
    /// of 0 or less get nothing. O(1) plus the array.
    ///
    /// - If the identity class of the node has its flag, the node goes into the array +3080.
    /// - For the types 2, 4, 5 (as 4), and 12: the node goes onto the stack +3072 if its equivalence class (positive
    ///   or negative) has no flag yet, and the class gets the flag. The identity class gets its flag.
    /// - TANGENT of a point, and IDENTICAL of a parametric curve: the identity class gets its flag.
    /// - Else the identity class gets its flag, and the node goes into the array +3080 and onto the stack +3072.
    fn autocon_first_node(
        &mut self,
        run: &mut AutoconRun,
        g: Id<GNode>,
        flags: &mut ClassFlags,
        pushed: &mut Vec<Id<GNode>>,
    ) {
        if self.is_variable_g(g) || self.non_application_node(g) || self.geometry(g).type_bit & SET_BITS != 0 {
            return;
        }
        let identity = self.g_nodes[g].identity_class;
        if identity <= 0 {
            return;
        }
        let k = usize::try_from(identity - 1).expect("a class more than 0");
        let identicals = run.identicals.as_mut().expect("the array of the identity classes");
        if flags.identity[k] {
            add_node_to_g_array(identicals, k, g);
            return;
        }
        let d_type = run.d_type;
        if (0..=12).contains(&d_type) && CLASS_TYPES >> d_type & 1 != 0 {
            let t = if d_type == 5 { 4 } else { d_type };
            let class = self.autocon_class(g, t);
            if class > 0 {
                let i = usize::try_from(class - 1).expect("a class more than 0");
                if !flags.positive[i] {
                    pushed.push(g);
                    flags.positive[i] = true;
                }
            } else if class < 0 {
                let i = usize::try_from(!class).expect("a negative class");
                if !flags.negative[i] {
                    pushed.push(g);
                    flags.negative[i] = true;
                }
            }
            flags.identity[k] = true;
            return;
        }
        let kind = self.geometry(g).kind.0;
        if (d_type == 7 && kind == 0) || (d_type == 8 && kind == 4) {
            flags.identity[k] = true;
            return;
        }
        flags.identity[k] = true;
        add_node_to_g_array(identicals, k, g);
        pushed.push(g);
    }

    /// `DCM2_g_node::equivalence_class(type)` (0x48cf80): CONCENTRIC +152, PARALLEL +148, IDENTICAL +144, EQUAL_RADIUS
    /// and 44 +156, 45 +160, else 0. O(1).
    pub(crate) fn autocon_class(&self, g: Id<GNode>, d_type: i32) -> i32 {
        let node = &self.g_nodes[g];
        match d_type {
            2 => node.classes[1],
            4 => node.classes[0],
            8 => node.identity_class,
            12 | 44 => node.classes[2],
            45 => node.classes[3],
            _ => 0,
        }
    }

    /// `put_node_on_stack(g, stack, flag)` (0x296770): a set with members sorts its member list by creation (slot 13)
    /// and puts each member, from the head. Each other node with no flag gets the flag and goes onto the stack. O(n).
    fn put_node_on_stack(&mut self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>, flagged: &mut BTreeSet<Id<GNode>>) {
        if self.geometry(g).type_bit & SET_BITS != 0 {
            let members = self.set_members_list(g);
            if self.g_lists[members].head().is_some() {
                self.sort_by_creation(members);
                for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    self.put_node_on_stack(m, stack, flagged);
                }
            }
        } else if flagged.insert(g) {
            stack.push(g);
        }
    }

    /// `move_node_to_list(g, target, set_list, &counter)` (0x296530). O(m) in the members of a set.
    ///
    /// - A node that is not a set and not a member goes to the head of `target`.
    /// - A member gets the negative number of its set (+48), and goes to the head of `target`. A set with no number
    ///   first gets the next number of the counter.
    /// - A set with no number gets the next number. A set with members sorts its member list by creation (slot 13),
    ///   and each member from the head goes as above. Then the set goes to the head of `set_list`.
    fn move_node_to_list(
        &mut self,
        g: Id<GNode>,
        target: Id<NodeList<GNode>>,
        set_list: Id<NodeList<GNode>>,
        counter: &mut i32,
    ) {
        if self.geometry(g).type_bit & SET_BITS == 0 {
            if let Some(set) = self.my_set(g) {
                if self.g_nodes[set].number == 0 {
                    *counter += 1;
                    self.g_nodes[set].number = *counter;
                }
                self.g_nodes[g].number = -self.g_nodes[set].number;
            }
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
            return;
        }
        if self.g_nodes[g].number == 0 {
            *counter += 1;
            self.g_nodes[g].number = *counter;
        }
        let members = self.set_members_list(g);
        if self.g_lists[members].head().is_some() {
            self.sort_by_creation(members);
            while let Some(m) = self.g_lists[members].head() {
                self.move_node_to_list(m, target, set_list, counter);
            }
        }
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(set_list), None);
    }

    /// The target of a node that `add_geom_to_list` and `init_for_autocon_apply_loop` give back: with no number
    /// (+48), the unknown list. Else the member list (slot 26) of the set of the unknown list with the opposite
    /// number. O(n) in the unknown list.
    fn autocon_home(&self, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> Id<NodeList<GNode>> {
        let number = self.g_nodes[g].number;
        if number == 0 {
            return unknown;
        }
        let set = nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .find(|&s| self.g_nodes[s].number.wrapping_add(number) == 0)
            .expect("the set of a member is in the unknown list");
        self.set_members_list(set)
    }

    /// Put `g` back at the head of its home list ([`Self::autocon_home`]), and its number becomes 0. O(n).
    fn autocon_send_home(&mut self, g: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        let home = self.autocon_home(g, unknown);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(home), None);
        self.g_nodes[g].number = 0;
    }

    /// `add_geom_to_list(type, g, list, unknown, flags, array, positive, negative)` (0x296940). O(n) for the home of a
    /// member, else O(1).
    ///
    /// - A variable node, a node that is not an application node, a set, a node that is not a geometry, and a node
    ///   with an identity class of 0 or less go home ([`Self::autocon_send_home`]).
    /// - A node whose identity class has its flag goes into the array +3080, then home.
    /// - For the types 2, 4, 5 (as 4), and 12: a node whose equivalence class has no flag goes to the end of `list`,
    ///   the class gets its flag, and the identity class gets its flag. Else the identity class gets its flag, and the
    ///   node goes home.
    /// - TANGENT of a point, and IDENTICAL of a parametric curve: the identity class gets its flag, and the node goes
    ///   home.
    /// - Else the identity class gets its flag, the node goes into the array +3080 and to the end of `list`.
    fn add_geom_to_list(
        &mut self,
        d_type: i32,
        g: Id<GNode>,
        list: Id<NodeList<GNode>>,
        unknown: Id<NodeList<GNode>>,
        flags: &mut ClassFlags,
        identicals: &mut [Vec<Id<GNode>>],
    ) {
        let geometry = self.geometry(g);
        let (type_bit, kind) = (geometry.type_bit, geometry.kind.0);
        let identity = self.g_nodes[g].identity_class;
        if self.is_variable_g(g)
            || self.non_application_node(g)
            || type_bit & (SET_BITS | NOT_GEOMETRY_BITS) != 0
            || identity <= 0
        {
            self.autocon_send_home(g, unknown);
            return;
        }
        let k = usize::try_from(identity - 1).expect("a class more than 0");
        if flags.identity[k] {
            add_node_to_g_array(identicals, k, g);
            self.autocon_send_home(g, unknown);
            return;
        }
        let to_list = |s: &mut Self| {
            let head = s.g_lists[list].head();
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), head);
        };
        if (0..=12).contains(&d_type) && CLASS_TYPES >> d_type & 1 != 0 {
            let t = if d_type == 5 { 4 } else { d_type };
            let class = self.autocon_class(g, t);
            let slot = if class > 0 {
                Some(&mut flags.positive[usize::try_from(class - 1).expect("a class more than 0")])
            } else if class < 0 {
                Some(&mut flags.negative[usize::try_from(!class).expect("a negative class")])
            } else {
                None
            };
            match slot {
                Some(seen) if !*seen => {
                    *seen = true;
                    flags.identity[k] = true;
                    to_list(self);
                }
                _ => {
                    flags.identity[k] = true;
                    self.autocon_send_home(g, unknown);
                }
            }
            return;
        }
        if (d_type == 7 && kind == 0) || (d_type == 8 && kind == 4) {
            flags.identity[k] = true;
            self.autocon_send_home(g, unknown);
            return;
        }
        flags.identity[k] = true;
        add_node_to_g_array(identicals, k, g);
        to_list(self);
    }

    /// `DCM2_idimension_system::autocon_evaluate(flag)` (0x2975e0): an evaluate with no output. The result is `false`
    /// if a step fails, and then `clean_up_abort` runs. O(n²) in the nodes, as the plan.
    ///
    /// 1. `set_pgm_solve_iteration(1)`, `reset(false, false, false, false)`, `order_dcm` if option 10110 is off, the
    ///    apply state 1, `splines_and_conics_set_from_previous`, and `initialise_nodes(false)`.
    /// 2. `resolve_geometries(0, null, 0, flag, false)`: `flag` goes to `prune_overconstrained` (refer to
    ///    [`Partition::autocon_prune`]).
    /// 3. With option 10110 on: the state 2, `reset_for_compute(false)`, and `jiggle_nodes()`. Else the state 2,
    ///    `reset_for_compute(false)`, `jiggle_nodes(37)`, `compute_resolved(true, false, false)`, the state 7,
    ///    `reset_for_compute(false)`, and `jiggle_nodes(41)`.
    /// 4. `compute_resolved(true, false, false)`, the state 1, `reset_for_compute(false)`,
    ///    `compute_resolved(false, false, false)`, and `set_solved_statuses`.
    /// 5. The word +2805 = 0, `set_e_status(1)`, and the statuses of the auto-dimension lists as in
    ///    `autodim_evaluate`: `process_pruned_only_bonds`, slot 344 of the v nodes of +2912 and +2920,
    ///    `process_statuses(0, false, true, false)`, and `reprocess_pruned_bonds`.
    /// 6. `splines_and_conics_set_from_previous`, the zero transforms of the regenerated splines of the resolved list,
    ///    and `mark_angle_underdefined`.
    ///
    /// # Panics
    ///
    /// For a parametric curve (`regenerate_parametrics`), and for the panics of the steps.
    pub(crate) fn autocon_evaluate(&mut self, p: Id<Partition>, flag: bool) -> bool {
        self.use_g2(p);
        self.solve_iteration = 1;
        self.reset_with(p, false, false, false, false);
        let v49 = self.globals.options.flag(AUTOCON_V49);
        if !v49 {
            self.order_dcm(p);
        }
        self.set_apply_transforms(p, ApplyState(1));
        self.splines_and_conics_set_from_previous(p);
        self.initialise_nodes(p, false);
        assert!(
            self.partitions[p].global_data.parametrics == 0,
            "DCM2_g_node_list::regenerate_parametrics (0x635f20) in autocon_evaluate comes with task C.1fl"
        );
        if !self.autocon_solve(p, flag, v49) {
            self.clean_up_abort(p);
            return false;
        }
        let partition = &mut self.partitions[p];
        partition.stale = false;
        partition.evaluated = false;
        partition.e_status = 1;
        let auto = self.partitions[p].auto_dimensions;
        let k = super::super::edit::status_slot(self.globals.apply_state.0);
        for d in nodes_of(&self.d_nodes, &self.d_lists, auto) {
            if self.d_nodes[d].s_status[k] == 14 {
                self.correct_pruned_status(d);
            }
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, auto) {
            let s = self.d_dcm_status(d);
            self.set_d_output_status(d, s);
        }
        if let Some(list) = self.partitions[p].auto_radii {
            self.set_r_list_output_statuses(list);
        }
        self.process_statuses_with(p, 0, false, true, false);
        for d in nodes_of(&self.d_nodes, &self.d_lists, auto) {
            self.correct_pruned_output_status(d);
        }
        self.set_from_previous_and_zero_spline_transforms(p);
        self.mark_angle_underdefined(p);
        true
    }

    /// The steps 2 thru 4 of [`Self::autocon_evaluate`]. The result is `false` if a step fails. O(n²).
    fn autocon_solve(&mut self, p: Id<Partition>, flag: bool, v49: bool) -> bool {
        self.partitions[p].autocon_prune = flag;
        let resolved = self.resolve_geometries(p);
        self.partitions[p].autocon_prune = false;
        if !resolved {
            return false;
        }
        self.set_apply_transforms(p, ApplyState(2));
        if !self.reset_for_compute(p, false) {
            return false;
        }
        if v49 {
            self.autocon_jiggle_nodes(p, None);
        } else {
            self.autocon_jiggle_nodes(p, Some(37));
            if !self.compute_resolved(p, true, false, false) {
                return false;
            }
            self.set_apply_transforms(p, ApplyState(7));
            if !self.reset_for_compute(p, false) {
                return false;
            }
            self.autocon_jiggle_nodes(p, Some(41));
        }
        if !self.compute_resolved(p, true, false, false) {
            return false;
        }
        self.set_apply_transforms(p, ApplyState(1));
        self.reset_for_compute(p, false) && self.compute_resolved(p, false, false, false) && self.set_solved_statuses(p)
    }

    /// `DCM2_idimension_system::jiggle_nodes(number)` (0x64cca0), or `jiggle_nodes()` (0x64cda0) with no number. O(n).
    ///
    /// With a number: the second jiggler gets `reset(number, +2808)` if the byte +2812 is set, else the jiggler gets
    /// `new_jiggle_number(number)`. Then the jiggle of the resolved and the unresolved list with 1.0, and the dynamic
    /// root update of the d lists. Then, if the byte +2812 is not set, the jiggler gets `new_jiggle_number(10)`.
    fn autocon_jiggle_nodes(&mut self, p: Id<Partition>, number: Option<i32>) {
        let second = self.partitions[p].second_jiggler_active;
        if let Some(n) = number {
            let partition = &mut self.partitions[p];
            if second {
                let start = partition.second_jiggle_start;
                let jiggler = partition
                    .second_jiggler
                    .get_or_insert(super::super::jiggle::Jiggler::new(11));
                jiggler.reset_period(n, start);
            } else {
                partition.jiggler.new_jiggle_number(n);
            }
        }
        self.jiggle_resolved_list(p, 1.0);
        self.jiggle_unresolved_list(p, 1.0);
        self.dynamic_root_update_lists(p);
        if number.is_some() && !second {
            self.partitions[p].jiggler.new_jiggle_number(10);
        }
    }

    /// `DCM2_idimension_system::init_for_autocon_apply_loop(type)` (0x297130). The result is `false` after a user
    /// abort. EQUAL_DISTANCE gives `true` at once. O(n).
    ///
    /// Each head of "autodim_list" (+2904) goes to a temporary list "gltemp" (a node with no number), or home (refer to
    /// [`Self::autocon_send_home`]). Then `reset_int` of the unknown list (the number of each node and member is 0),
    /// "gltemp" goes into the unknown list (each head to the head), and "autodim_list" goes.
    pub(super) fn init_for_autocon_apply_loop(&mut self, run: &mut AutoconRun) -> bool {
        if run.d_type == 13 {
            return true;
        }
        let p = run.p;
        let unknown = self.partitions[p].unknown;
        let temporary = self.g_lists.insert(NodeList::new());
        self.owner.insert(temporary, p);
        if let Some(list) = run.list {
            while let Some(g) = self.g_lists[list].head() {
                if self.g_nodes[g].number == 0 {
                    move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(temporary), None);
                } else {
                    self.autocon_send_home(g, unknown);
                }
            }
        }
        for g in self.g_list_tree(unknown) {
            self.g_nodes[g].number = 0;
        }
        while let Some(g) = self.g_lists[temporary].head() {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        }
        self.owner.remove(&temporary);
        self.g_lists.remove(temporary);
        if let Some(list) = run.list.take() {
            self.owner.remove(&list);
            self.g_lists.remove(list);
        }
        !self.user_abort(false)
    }

    /// `DCM2_idimension_system::autocon_completed()` (0x2974b0): the stacks +3072 and +3048 and the heaps go, then
    /// `reset(false, false, true, false)`. O(n).
    pub(super) fn autocon_completed(&mut self, run: &mut AutoconRun) {
        run.first = None;
        run.candidates.clear();
        run.rejected = super::apply::RejectedHeap::default();
        self.reset_with(run.p, false, false, true, false);
    }
}

/// The three flag vectors of `initialise_autoconstraining` and `add_geom_to_list`.
struct ClassFlags {
    /// The identity classes (v143, the size +2508)
    identity: Vec<bool>,
    /// The positive equivalence classes (v146)
    positive: Vec<bool>,
    /// The negative equivalence classes (v149)
    negative: Vec<bool>,
}

/// `add_node_to_g_array(array, k, g)` (0x296100): `g` goes at the end of the entry k, if the entry does not have it.
/// O(m) in the entry.
fn add_node_to_g_array(array: &mut [Vec<Id<GNode>>], k: usize, g: Id<GNode>) {
    let entry = &mut array[k];
    if !entry.contains(&g) {
        entry.push(g);
    }
}
