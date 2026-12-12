//! The application of the candidates: `DCM2_idimension_system::apply_all_constraints` (0x2a1430) and
//! `apply_individual_constraints` (0x2a0ff0).
//!
//! All candidates go into the model at once (`add_constraint` into the auto-dimension list +2912), and the model is
//! evaluated. A candidate whose d node does not solve (`check_autodim`) goes to the heap of the rejected candidates,
//! and the model is evaluated again until no candidate goes. If the count of the over-defined constraints increased
//! (or the geometry moved, with the movement check), all candidates go to the heap. Else each kept candidate of a
//! type that is not a class type goes to the application (`output_constraint`). Then the candidates of the heap are
//! tried one at a time.

use std::collections::BTreeSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::DType;
use dcm_types::{AppPtr, ffi};

use super::super::nodes::{DNode, GNode};
use super::super::{Partition, System};
use super::candidates::{CLASS_TYPES, type_in};
use super::frame::AutoconRun;
use super::{AUTOCON_MAX_CONSTRAINTS, Candidate, not_ported};
use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The public status `D_SOLVED` (+216 of a v node).
const D_SOLVED: i32 = 11;

/// A heap object with its heap index (`DCM2_heap_object` +8).
struct Item<T> {
    /// The object
    value: T,
    /// The heap index
    index: i32,
}

impl<T> HeapItem for Item<T> {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

/// The heap of the rejected candidates (+3064, `DCM2_heap(con_heap_sort_fn)`): each candidate is a
/// `DCM2_heap_constraint` (0x68 bytes, `move_to_heap` 0x2962c0) with the data of the candidate.
#[derive(Default)]
pub(crate) struct RejectedHeap {
    /// The objects of the heap
    items: Arena<Item<Candidate>>,
    /// The heap
    heap: Heap<Item<Candidate>>,
}

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::apply_all_constraints(T, overdefined, L, A, check, mL, mA)` (0x2a1430). The result
    /// is `false` after a user abort or a failed evaluate. O(c · n²) for c candidates.
    ///
    /// 1. An abort gives `false`, and no candidate gives `true`.
    /// 2. Each candidate of the stack +3048, from the top, gets its d node (`add_constraint`, the bit 4 of +228) and
    ///    its measure with the resolutions L and A (`DCM2_candidate_constraint::measure`, 0x298ce0).
    /// 3. `autocon_evaluate(false)`. A failure erases the d nodes and gives `false`.
    /// 4. The candidates go from the stack into the heap of `cc_heap_sort_fn` (0x295e80) with their positions, and
    ///    from the heap onto a stack. A candidate whose d node does not solve (`check_autodim`) goes to the heap of
    ///    the rejected candidates, and its d node goes. While a candidate went: `re_initialise`, `autocon_evaluate`,
    ///    and the test of the kept candidates again.
    /// 5. The count of the over-defined constraints, or with `check` (the tolerances mL and mA of the movement check)
    ///    the movement test of the kept candidates ([`Self::autocon_moved`]), selects:
    ///    more over-defined constraints send each kept candidate to the rejected heap. Else each kept candidate of a
    ///    type that is not a class type goes to `output_constraint`, and its d node goes.
    /// 6. Then `re_initialise` and `autocon_evaluate` if a candidate went, and `apply_individual_constraints`.
    pub(super) fn apply_all_constraints(
        &mut self,
        run: &mut AutoconRun,
        overdefined: i32,
        tolerances: [f64; 2],
        check: Option<[f64; 2]>,
    ) -> bool {
        let p = run.p;
        if self.user_abort(false) {
            return false;
        }
        if run.candidates.is_empty() {
            return true;
        }
        let list = self.partitions[p].auto_dimensions;
        for i in (0..run.candidates.len()).rev() {
            let d = self.add_candidate_constraint(&run.candidates[i], list);
            run.candidates[i].node = Some(d);
            let saved = self.globals.resolutions;
            self.globals.resolutions.linear = tolerances[0];
            self.globals.resolutions.angular = tolerances[1];
            self.measure_candidate(&mut run.candidates[i]);
            self.globals.resolutions = saved;
        }
        run.current = None;
        if !self.autocon_evaluate(p, false) {
            while let Some(c) = run.candidates.pop() {
                if let Some(d) = c.node {
                    self.erase_d_node(d);
                }
            }
            return false;
        }
        let stack = self.cc_heap_order(run);
        let mut kept: Vec<Candidate> = Vec::new();
        let mut rejected = false;
        for c in stack.into_iter().rev() {
            if self.check_autodim(c.node.expect("the d node of a candidate")) {
                kept.push(c);
            } else {
                self.reject_candidate(run, c);
                rejected = true;
            }
        }
        while rejected {
            self.re_initialise_partition(p);
            if !self.autocon_evaluate(p, false) {
                while let Some(c) = kept.pop() {
                    if let Some(d) = c.node {
                        self.erase_d_node(d);
                    }
                }
                return false;
            }
            let again: Vec<Candidate> = kept.drain(..).rev().collect();
            rejected = false;
            for c in again.into_iter().rev() {
                if self.check_autodim(c.node.expect("the d node of a candidate")) {
                    kept.push(c);
                } else {
                    self.reject_candidate(run, c);
                    rejected = true;
                }
            }
        }
        let flagged: BTreeSet<Id<DNode>> = kept.iter().filter_map(|c| c.node).collect();
        let moved = self.autocon_moved(p, overdefined, check, &flagged);
        if kept.is_empty() {
            run.current = None;
            return self.apply_individual_constraints(run, overdefined, check);
        }
        let mut evaluate = moved;
        if moved {
            while let Some(c) = kept.pop() {
                self.reject_candidate(run, c);
            }
            run.current = None;
        } else {
            let class = type_in(run.d_type, CLASS_TYPES, 13);
            for c in kept.into_iter().rev() {
                run.current = c.node;
                if let Some(d) = c.node
                    && !class
                {
                    self.output_constraint(d, c.help);
                    self.erase_d_node(d);
                    run.current = None;
                    evaluate = true;
                }
            }
            run.current = None;
        }
        if evaluate {
            self.re_initialise_partition(p);
            if !self.autocon_evaluate(p, false) {
                return false;
            }
        }
        self.apply_individual_constraints(run, overdefined, check)
    }

    /// The test of the over-defined constraints and of the movement in the apply loops: with no more over-defined
    /// constraints than at the start and `check` (mL, mA), `autocon_moved_on_evaluate(mL, mA)` (0x29d2b0,
    /// [`super::moved`]) with the candidate d nodes `flagged` (the bit 4 of +228). Else `true` if the count increased.
    /// O(n).
    fn autocon_moved(
        &mut self,
        p: Id<Partition>,
        overdefined: i32,
        check: Option<[f64; 2]>,
        flagged: &BTreeSet<Id<DNode>>,
    ) -> bool {
        let now = self.autocon_overdefined(p);
        match check {
            Some(movement) if overdefined >= now => self.autocon_moved_on_evaluate(p, movement, flagged),
            _ => overdefined < now,
        }
    }

    /// The heap of `cc_heap_sort_fn` (0x295e80) in `apply_all_constraints`: each candidate from the top of the stack
    /// +3048 goes in with its position (0.0, 1.0, ...), then the heap gives them back. The result is the stack of the
    /// removals, from the bottom. O(c log c).
    ///
    /// The order function compares the measures of the candidates (+32, `DCM2_candidate_constraint::measure`), not
    /// their weights, with the linear resolution L (manager globals +88, through the g node +64 of the first node):
    /// `mb − L ≤ ma` and `ma ≤ L + mb` compares the positions (`pb ≤ pa`), `mb − L ≤ ma` alone gives `true`. `gdb`
    /// measured the API model of the seed 2385: the three COINCIDENT candidates with help points have the measures
    /// 0.0233, 0.0975, and 0.0586, and their weights are 0.0.
    ///
    /// # Panics
    ///
    /// For a candidate whose measure has no port, at its first read.
    fn cc_heap_order(&self, run: &mut AutoconRun) -> Vec<Candidate> {
        let linear = self.globals.resolutions.linear;
        // The measure (+32) is 0.0 from the constructor (0x298c90) if `measure` did not write it.
        let measure = |c: &Candidate| {
            if let Some(stop) = c.measure_stop {
                not_ported(stop, 0x29_5e80);
            }
            c.measured.unwrap_or(0.0)
        };
        let greater = |a: &Item<(Candidate, f64)>, b: &Item<(Candidate, f64)>| {
            let (wa, wb) = (measure(&a.value.0), measure(&b.value.0));
            if wb - linear <= wa {
                if wa <= linear + wb {
                    return b.value.1 <= a.value.1;
                }
                return true;
            }
            false
        };
        let mut items = Arena::new();
        let mut heap = Heap::new();
        let mut position = 0.0;
        while let Some(c) = run.candidates.pop() {
            let id = items.insert(Item {
                value: (c, position),
                index: -1,
            });
            position += 1.0;
            heap.insert(&mut items, id, greater);
        }
        let mut stack = Vec::new();
        while let Some(id) = heap.remove_root(&mut items, greater) {
            let item = items.remove(id).expect("the heap gives an item of the arena");
            stack.push(item.value.0);
        }
        stack
    }

    /// `move_to_heap(candidate, heap +3064)` (0x2962c0) and the erase of the d node of the candidate: the candidate
    /// keeps its dimension, its nodes, its priority, its weight, its measure, and its creation number. O(1).
    fn reject_candidate(&mut self, run: &mut AutoconRun, mut c: Candidate) {
        let node = c.node.take();
        let id = run.rejected.items.insert(Item { value: c, index: -1 });
        let (items, heap) = (&mut run.rejected.items, &mut run.rejected.heap);
        heap.insert(items, id, |a, b| self.con_heap_sort(&a.value, &b.value));
        if let Some(d) = node {
            self.erase_d_node(d);
        }
    }

    /// `con_heap_sort_fn(a, b)` (0x295ed0): the order of the heap of the rejected candidates. Each compare of two
    /// doubles uses the angular resolution A (manager globals +96). O(1).
    ///
    /// 1. A higher priority of b gives `true`, then a higher weight of b.
    /// 2. Two measures: a higher measure of a gives `true`.
    /// 3. The count of the lines of each candidate: a smaller count of a gives `true`.
    /// 4. The fixed state (+140 not 0) of g1, then of g2: a difference gives the state of a.
    /// 5. The two nodes of each candidate in the order of `relative_rank` (slot 141). Then the identity classes, the
    ///    relative rank of the second nodes or of the first nodes, and the creation numbers: a higher creation number
    ///    of b gives `true`.
    ///
    /// # Panics
    ///
    /// For a measure that the port does not have, at its read.
    fn con_heap_sort(&self, a: &Candidate, b: &Candidate) -> bool {
        let tol = self.globals.resolutions.angular;
        if (a.priority - b.priority).abs() > tol {
            return b.priority > a.priority;
        }
        if (a.weight - b.weight).abs() > tol {
            return b.weight > a.weight;
        }
        for c in [a, b] {
            if let Some(stop) = c.measure_stop {
                not_ported(stop, 0x29_5ed0);
            }
        }
        if let (Some(ma), Some(mb)) = (a.measured, b.measured)
            && (ma - mb).abs() > tol
        {
            return ma > mb;
        }
        let first = |c: &Candidate| c.nodes[0].expect("a first node");
        let line = |g: Id<GNode>| i32::from(self.geometry(g).kind == crate::model::kinds::GeometryKind::LINE);
        let (a1, b1) = (first(a), first(b));
        let (mut la, mut lb) = (line(a1), line(b1));
        if let Some(a2) = a.nodes[1] {
            la += line(a2);
            lb += line(b.nodes[1].expect("a second node"));
        }
        if la != lb {
            return la < lb;
        }
        let free = |g: Id<GNode>| self.g_nodes[g].fixed.0 != 0;
        let result = free(a1);
        if result != free(b1) {
            return result;
        }
        let creation = || b.creation > a.creation;
        let (mut x1, mut x2) = (a1, a.nodes[1]);
        if let Some(a2) = x2 {
            let result = free(a2);
            if result != free(b.nodes[1].expect("a second node")) {
                return result;
            }
            if self.g_relative_rank(a1, a2) == -1 {
                (x1, x2) = (a2, Some(a1));
            }
        }
        let (mut y1, mut y2) = (b1, b.nodes[1]);
        if let Some(b2) = y2
            && self.g_relative_rank(b1, b2) == -1
        {
            (y1, y2) = (b2, Some(b1));
        }
        let class = self.g_nodes[x1].identity_class;
        let rank = if class > 0 && class == self.g_nodes[y1].identity_class {
            let Some(x2) = x2 else {
                return creation();
            };
            let y2 = y2.expect("a second node");
            let class = self.g_nodes[x2].identity_class;
            if class > 0 && class == self.g_nodes[y2].identity_class {
                return creation();
            }
            self.g_relative_rank(x2, y2)
        } else {
            self.g_relative_rank(x1, y1)
        };
        if rank == 0 {
            return creation();
        }
        rank == -1
    }

    /// `DCM2_idimension_system::add_constraint(candidate)` (0x2a29f0): the d node of the dimension between g1 and g2
    /// in the list `list` (the constructor 0x405980), `just_constructed`, slot 51 (`initialise(false, true,
    /// false)`), and `setup_for_autocon` (a cleaner with no state in the port). The flag bit 4 of +228 has no reader
    /// in the port. O(1).
    ///
    /// A SYMMETRIC gets `DCM2_symmetric_d_node(dimension, g1, g2, g3, list, null, false, 3)` (0x40df50) with the axis
    /// g3 at +312, and only `just_constructed`: no slot 51. The d node is not in the dimension list of its partition,
    /// thus its hx node does not put it into the application d nodes of g3.
    ///
    /// # Panics
    ///
    /// A NORMAL gets `DCM2_normal_d_node(dimension, g1, g2, list, null, false)` (0x73ea00): +312 is null, +320 is
    /// the node itself, and the dimension data +84 gets slot 26 of the `DCM2_dimension`
    /// (`DCM2_dimension::norm_alignment`, 0x388de0): 3. Then the steps of a plain d node. The port of the NORMAL
    /// stays behind the named stop:
    ///
    /// Measured by task C.1pf (main 9ed43db2 and the fill of a public variable): without the stop, 34 api seeds go
    /// to later stops (14 `DCM2_normal_d_node::support` with a different d node at +320, 11 the erase of a NORMAL with
    /// its support d nodes, 8 `DCM2_st_same_normal`, 1 `DCM2_find_path` of `radius_implies_pp_distance`), and the
    /// seeds 1490 and 3479 to a difference. In 1490 (entry 8921), the original computes six `equation_residual`
    /// callbacks more: in the `resolve_more` of `autocon_evaluate`, `resolve_level` of the circle 92 (a g node term of
    /// the non-linear equation 100) gets the code 23, and `DCM2_local_subdiagram::mark_resolved` (0x683c90) makes
    /// the rank test with the finite differences of the three components of the circle
    /// (`DCM2_nl_equation_row::write_derivative`, `DCM2_cf_node::derivative_value`, 0x2d4eb0). The port gives the
    /// code 0 to the circle 92 there (`g_node_resolvable`), then goes to `calculate_s_index`. In 3479 (entry 7232),
    /// the value of an `equation_residual` differs (-0.010283038949222778 in the original, -0.010488699728207429 in
    /// the port), with no cause found yet.
    ///
    /// # Panics
    ///
    /// For EQUAL_DISTANCE and NORMAL (task C.1fl).
    fn add_candidate_constraint(&mut self, c: &Candidate, list: Id<crate::model::list::NodeList<DNode>>) -> Id<DNode> {
        if matches!(c.kind, 13 | 18) {
            not_ported("add_constraint of an EQUAL_DISTANCE or a NORMAL candidate", 0x2a_29f0);
        }
        let [g1, g2, g3, _] = c.nodes;
        let (g1, g2) = (g1.expect("a first node"), g2.expect("a second node"));
        let d = self.construct_internal_d_node(g1, g2, ConstraintKind(c.kind), list, Some(0.0));
        if c.kind == ConstraintKind::NORMAL.0 {
            self.d_nodes[d].normal = Some(crate::system::normal::NormalPart::Normal(Default::default()));
            self.d_nodes[d].data.alignments[3] = 3;
        }
        if c.kind == ConstraintKind::SYMMETRIC.0 {
            self.d_nodes[d].extra[0] = Some(g3.expect("a SYMMETRIC candidate has its axis"));
            self.just_constructed(d);
            return d;
        }
        self.set_help_sources(d, c.help);
        self.just_constructed(d);
        self.initialise_d_node_with(d, Some(false));
        d
    }

    /// `DCM2_candidate_constraint::measure()` (0x298ce0), with the resolutions L and A. O(1).
    ///
    /// Two splines with COINCIDENT have no port (task C.1fl). A pair that `DCM2_dm_measurable_dimension` accepts gets
    /// `DCM2_dm_measure_dimension(G1, G2, T, null)` (0x38cd10) and the flag. Else `DCM2_dm_distance` of the d node.
    /// The port keeps a measure that it has no port for as a stop at its first read.
    fn measure_candidate(&self, c: &mut Candidate) {
        let [g1, g2, ..] = c.nodes;
        let (g1, g2) = (g1.expect("a first node"), g2.expect("a second node"));
        let globals = self.bond_globals();
        let view = globals.view;
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        if !crate::measure::dimension_points::dm_measurable_dimension(&b1, &b2, c.kind) {
            match c.node {
                Some(d) if c.kind == ConstraintKind::SYMMETRIC.0 => {
                    // `DCM2_dm_distance(&m, G1, G2, dd, 0, false, 0.0, null, null, null, false)` (0x395570) of the
                    // dimension data of the d node: a `true` flag gives the measure.
                    let tol = crate::measure::correct_points::PointTolerances {
                        linear: self.globals.resolutions.linear,
                        accuracy: globals.accuracy,
                        prepare_undone: self.globals.prepare_undone,
                        circle_help_points: globals.circle_help_points,
                    };
                    let data = self.d_nodes[d].data;
                    let (ok, m) = crate::measure::correct_points::dm_distance_with_globals(
                        &b1, &b2, &data, 0, false, 0.0, &globals, tol,
                    );
                    if ok {
                        c.measured = Some(m);
                    }
                }
                _ => c.measure_stop = Some("DCM2_dm_distance of DCM2_candidate_constraint::measure (0x298ce0)"),
            }
            return;
        }
        let value = match c.kind {
            0 | 6 | 7 => crate::measure::dimension_points::dm_measure_dimension(&b1, &b2, c.kind, &globals),
            1 | 4 | 5 => {
                let (d1, d2) = (b1.direction(&view), b2.direction(&view));
                let angle = d3u::maths::atan2(d1.cross(d2), d1.dot(d2));
                if angle < 0.0 {
                    angle + std::f64::consts::TAU
                } else {
                    angle
                }
            }
            2 => {
                let difference: Vec2 = b1.value(&view) - b2.value(&view);
                difference.length()
            }
            12 => b1.radius(&view) - b2.radius(&view),
            _ => {
                c.measure_stop = Some("DCM2_dm_measure_dimension of DCM2_candidate_constraint::measure (0x38cd10)");
                return;
            }
        };
        c.measured = Some(value);
    }

    /// `check_autodim(d)` (0x296660): the d node of a candidate solves. A SYMMETRIC must have its symmetry star (slot
    /// 288, +320). A d node that is not SYMMETRIC or EQUAL_DISTANCE, with option 10100 not 1, must not have the
    /// internal status 15. Then the public status (+216) is 11 (`D_SOLVED`). O(1).
    ///
    /// # Panics
    ///
    /// For EQUAL_DISTANCE (task C.1fl).
    fn check_autodim(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        if node.kind == ConstraintKind::SYMMETRIC {
            return node.star.is_some() && node.status == D_SOLVED;
        }
        if node.kind == ConstraintKind::EQUAL_DISTANCE {
            not_ported("check_autodim of an EQUAL_DISTANCE", 0x29_6660);
        }
        let k = super::super::edit::status_slot(self.globals.apply_state.0);
        if self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) != 1 && node.s_status[k] == 15 {
            return false;
        }
        node.status == D_SOLVED
    }

    /// `DCM2_idimension_system::output_constraint(d)` (0x297360): the apply state 0, slot 23 of the dimension
    /// (`output_auto_constraint(g1, g2, G1, G2)`, 0x380d40): the callback `automatic_constraint(T, g1, g2, ag1, ag2,
    /// null, null, 0.0, 0.0)`, then the apply state of the start (r13 at 0x297382). g1 and g2 are the g nodes of the
    /// bonds at the construction (d +256 and +264, [`Self::initial_g_node`]): a split of the evaluate can move a bond
    /// onto a split child. O(1).
    ///
    /// A SYMMETRIC gets `DCM2_dimension::output_auto_constraint(g1, g2, g3, G1, G2, G3)` (0x387bf0) with the g nodes
    /// of the two bonds now (the list of the bond +120 and of its pair) and the axis g3 (slot 287): the callback
    /// `automatic_constraint3(T, g1, g2, g3, ag1, ag2, ag3)`.
    fn output_constraint(&mut self, d: Id<DNode>, help: super::candidates::Help) {
        let p = self.partition_of_d(d);
        self.use_g2(p);
        let saved = self.globals.apply_state;
        self.set_apply_transforms(p, crate::model::view::ApplyState(0));
        let node = &self.d_nodes[d];
        let kind = node.kind.0;
        let [h1, h2] = node.bonds;
        let d_type = DType::try_from(ffi::DCM_d_type(kind)).expect("a candidate has a public type");
        if node.kind == ConstraintKind::SYMMETRIC {
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let g3 = node.extra[0].expect("a SYMMETRIC d node has its axis at +312");
            let nodes = [g1, g2, g3].map(|g| Some(super::super::delete::g_node_handle(g)));
            let apps: [AppPtr; 3] = [g1, g2, g3].map(|g| self.geometry(g).app);
            self.send_frustum_reads();
            self.app.automatic_constraint3(d_type, nodes, apps);
        } else {
            let (g1, g2) = (self.initial_g_node(h1), self.initial_g_node(h2));
            let nodes = [Some(g1), Some(g2)].map(|g| g.map(super::super::delete::g_node_handle));
            let apps: [AppPtr; 2] = [self.geometry(g1).app, self.geometry(g2).app];
            self.send_frustum_reads();
            let (points, values) = crate::measure::generate_dimensions::HelpEnd::outputs(help);
            self.app.automatic_constraint(d_type, nodes, apps, points, values);
        }
        self.set_apply_transforms(p, saved);
    }

    /// `DCM2_idimension_system::apply_individual_constraints(T, overdefined, check, mL, mA)` (0x2a0ff0). The result
    /// is `false` after a user abort. O(c · n²).
    ///
    /// For each candidate that the heap of `con_heap_sort_fn` (0x295ed0) gives, after the abort test:
    ///
    /// 1. With option 10100 not 1, `check_d` of the candidate: the result 2 deletes it.
    /// 2. `add_constraint` gives the current d node (+2944), then `autocon_evaluate(false)`. A failure erases it and
    ///    ends the loop.
    /// 3. A d node that does not solve: `re_initialise`, the erase, and `autocon_evaluate(false)` (a failure ends the
    ///    loop).
    /// 4. Else the over-defined test as in `apply_all_constraints`: a failed test gives the step 3. Else a type that is
    ///    not a class type goes to `output_constraint`, then `re_initialise`, the erase, and `autocon_evaluate`. A
    ///    class type keeps the d node. Then `autodim_terminate(true)` ends the loop (task C.1fl).
    ///
    /// Then the remaining candidates of the heap go, and the result is the abort test.
    fn apply_individual_constraints(
        &mut self,
        run: &mut AutoconRun,
        overdefined: i32,
        check: Option<[f64; 2]>,
    ) -> bool {
        let p = run.p;
        if self.user_abort(false) {
            return false;
        }
        if run.rejected.heap.is_empty() {
            return true;
        }
        let list = self.partitions[p].auto_dimensions;
        let class = type_in(run.d_type, CLASS_TYPES, 13);
        while let Some(c) = self.pop_rejected(run) {
            if self.user_abort(false) {
                break;
            }
            if self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) != 1 {
                if c.nodes[3].is_some() {
                    not_ported("check_d of a candidate with four nodes", 0x2a_0ff0);
                }
                let [g1, g2, g3, _] = c.nodes;
                let (g1, g2) = (g1.expect("a first node"), g2.expect("a second node"));
                let result = match g3 {
                    Some(g3) => self.autocon_check_d3(p, c.kind, g1, g2, g3),
                    None => self.autocon_check_d(p, c.kind, c.help, g1, g2),
                };
                if result == super::super::check::NOT_POSSIBLE {
                    continue;
                }
            }
            let d = self.add_candidate_constraint(&c, list);
            run.current = Some(d);
            if !self.autocon_evaluate(p, false) {
                self.erase_d_node(d);
                run.current = None;
                break;
            }
            let solved = self.check_autodim(d);
            if !solved || self.autocon_moved(p, overdefined, check, &BTreeSet::from([d])) {
                self.re_initialise_partition(p);
                self.erase_d_node(d);
                run.current = None;
                if !self.autocon_evaluate(p, false) {
                    break;
                }
                continue;
            }
            if !class {
                self.output_constraint(d, c.help);
                self.re_initialise_partition(p);
                self.erase_d_node(d);
                run.current = None;
                if !self.autocon_evaluate(p, false) {
                    break;
                }
                continue;
            }
            if self.autodim_terminate_with_overdefined(p) {
                break;
            }
        }
        run.current = None;
        while self.pop_rejected(run).is_some() {}
        !self.user_abort(false)
    }

    /// `DCM2_heap::remove` of the heap of the rejected candidates. O(log c).
    fn pop_rejected(&self, run: &mut AutoconRun) -> Option<Candidate> {
        let (items, heap) = (&mut run.rejected.items, &mut run.rejected.heap);
        let id = heap.remove_root(items, |a, b| self.con_heap_sort(&a.value, &b.value))?;
        items.remove(id).map(|item| item.value)
    }

    /// `DCM2_idimension_system::autodim_terminate(true)` (0x2a5c40): `true` if no node of the resolved list (from the
    /// head) is under-defined (the internal status 13). Else `false` with an over-defined v node
    /// (`autodim_any_overdefined`), and else the balance test (`balance_exhausted`). O(n).
    ///
    /// # Panics
    ///
    /// For a node with a member list (`any_under_defined` of a set, task C.1fl).
    fn autodim_terminate_with_overdefined(&mut self, p: Id<Partition>) -> bool {
        let resolved = self.partitions[p].resolved;
        let mut found = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            if self.s_status(g) == super::S_UNDERDEFINED {
                found = true;
                break;
            }
            if self.g_nodes[g].app_set.is_some() {
                not_ported("any_under_defined of a set in autodim_terminate", 0x2a_5c40);
            }
        }
        if !found {
            return true;
        }
        if self.autodim_any_overdefined(p) {
            return false;
        }
        self.balance_exhausted(p)
    }

    /// The nodes of the auto-dimension list (+2912), from the head. O(n).
    pub(super) fn autocon_list_nodes(&self, p: Id<Partition>) -> Vec<Id<DNode>> {
        nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].auto_dimensions)
    }

    /// The g node of the first bond of a d node (+256) and of its second bond (+264). O(1).
    pub(super) fn d_end_nodes(&self, d: Id<DNode>) -> [Id<GNode>; 2] {
        let [h1, h2] = self.d_nodes[d].bonds;
        [self.bonds[h1].g_node, self.bonds[h2].g_node]
    }
}
