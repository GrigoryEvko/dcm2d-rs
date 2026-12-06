//! `DCM2_add_implied_line_point_coincidences(unknown_list, system_dimension_list, global data)` (0x9f2340, decompiled
//! line 804 of `prune_overconstrained`) with `solve_geometry` (0x9eabd0), `solve_support` (0x9ea620), and
//! `DCM2_fixed_finder` (0x4c2290), task X.6, part c.
//!
//! The rule makes an internal d node between a line and a fixed geometry for each bond of the line that the fixed
//! geometry implies, and it erases each such d node in the same call. Each d node takes a creation number from the
//! counter of the v nodes (manager +40), thus the rule changes the creation numbers after it.
//!
//! Measured with `gdb` in `l6_comsol_position`, `l6_oracle_position`, `l6_two_adds`, and `x2_comsol_` `model1`,
//! `model2`, `model3`, `polygon`, `fillet`, `circles`, `mirror`, `pattern`, and `points` (all hits):
//!
//! - The constructor at 0x9f527b stores its node in `[rbp-0x3B48]` (v259), thus it is the constructor of the
//!   decompiled line 747 (the branch of `fixed_set` and `find_fixed_in_set`). The constructor at 0x9f50c8 stores into
//!   `[rbp-0x3B20]` (v264) and is the constructor of line 671 (the branch of the fixed finder). The notes of task X.6,
//!   part b gave the two lines the other way.
//! - Line 747 makes a COINCIDENT between the line and a fixed point. Line 671 makes a PARALLEL or a PERPENDICULAR
//!   between the line and a fixed line (`x2_comsol_model2` and `fillet`).
//! - With one implied bond, the erase occurs at 0x9f4373 (the node of line 671) or at 0x9f4388 (line 747).
//! - With two bonds, `solve_geometry` gives `true` in each hit (the root 0 of `DCM2_set_g_g_root`, the compute status
//!   2). Then the query of the fixed points finds one point, and `all_coincident_to` gives `true` for it. Thus no
//!   `make_constraint` occurs, and the rule gives `false` in each call. The erase occurs at 0x9f42b2 or 0x9f42c7.
//! - The slot 210 of the new d node (`update_type_classes(true, true)`) makes the two bond items, and no type class
//!   merges (no call of 0xb3ae10 or 0xb3ae50).
//! - `solve_support` returns at once for a fixed partner. For a free partner line, it finds the fixed line through
//!   `find_fixed_in_set(i_am)` (line 89 or line 110) and calls `DCM2_gm_make_perpendicular`, or
//!   `DCM2_gm_make_parallel` in `x2_fixed_direction`. That scenario makes no d node: its two bonds of the walk are
//!   bonds of the application (a COINCIDENT with a fixed point and a PARALLEL), and `solve_geometry` runs on them.

use std::collections::{HashMap, HashSet};

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::{CircleLoopStep, IdenticalCircleLoop};
use crate::branch::jb;
use crate::construct::geometry::BondGeometry;
use crate::construct::midstar::lines_intersect;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::transform::Transform2d;
use crate::model::view::TransformSlots;
use crate::numeric::cache::a_dimension;
use crate::numeric::identity::ParallelMode;
use crate::system::effectively_fixed::geometries_coincident;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, VNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// Bit 0 of the d node flag word +296: an identity (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The bond type 1 of `find_fixed_in_set`: the property bit 1 (+284), a CONCENTRIC.
const CONCENTRIC_BONDS: u32 = 1;
/// The bond type 3 of the fixed finder and of `find_fixed_in_set`: the property bit 3, a PARALLEL or a PERPENDICULAR.
const ANGULAR_BONDS: u32 = 3;
/// `CSWTCH_2401` (0xba6d40): the bond type of `find_fixed_in_set` for the geometry types 0 to 3.
const FIXED_IN_SET_BONDS: [u32; 4] = [1, 2, 2, 2];
/// The apply-transforms states whose transform is one slot with no composition (`DCM2_geometry::transform`,
/// 0x5b4480), and whose slot `dcm_set_transform_for_drag` (0x5b5fc0) writes.
const PLAIN_STATES: [i32; 8] = [0, 1, 2, 3, 7, 10, 11, 12];

/// `DCM2_fixed_finder` (the constructor 0x4c2290 with the bond type 3): the cache of `find_from` (0x4c26a0).
///
/// The cache maps the creation number (g node slot 22) of each node that a search reached to the index of the result
/// of that search. The results array (+8) starts with a null entry.
#[derive(Debug)]
struct FixedFinder {
    /// The results (the `D3U_xarray_ptr_generic` at +8)
    results: Vec<Option<Id<GNode>>>,
    /// The index of the result of each creation number (the red-black tree at +24)
    cache: HashMap<i32, usize>,
}

impl FixedFinder {
    /// The constructor (0x4c2290): the results array with one null entry and an empty cache. O(1).
    fn new() -> Self {
        Self {
            results: vec![None],
            cache: HashMap::new(),
        }
    }
}

/// The two implied bonds of the walk of one line: the bond of the walk and the fixed geometry that implies it.
#[derive(Debug, Default)]
struct Implied {
    /// The bond of the branch of the fixed finder (v267) and its fixed line (v252)
    first: Option<(Id<Bond>, Id<GNode>)>,
    /// The bond of the branch of `fixed_set` (v266) and its fixed geometry (v250)
    second: Option<(Id<Bond>, Id<GNode>)>,
    /// The d node of line 671 (v264) and of line 747 (v259)
    made: [Option<Id<DNode>>; 2],
    /// The stack v270 in the order of the pushes
    pushed: Vec<Id<Bond>>,
    /// The nodes with the flag v260: the identicals of each fixed point of the second branch
    flagged: HashSet<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_add_implied_line_point_coincidences(unknown_list, system_dimension_list, global data)` (0x9f2340) on the
    /// partition `p`. The result is `true` if the rule made a COINCIDENT. O(n·b + k·m) for n lines with b bonds each,
    /// and k candidates of m fixed points, plus the searches.
    ///
    /// 1. The fixed points of the unknown list (+140 is 0, the type 0, not dragged directly), one of each set of
    ///    active identicals, in the order of the list. Their positions (slot 50, `point_value(true)`) go into the query
    ///    of [`Self::points_near_line`].
    /// 2. Each line of the unknown list that is not fixed and has no flag gets the flag on its identicals. A line with
    ///    a fixed set gets no more steps. Each other line gets [`Self::implied_coincidences_of_line`].
    ///
    /// # Panics
    ///
    /// For the paths of [`Self::implied_coincidences_of_line`] that no recorded scenario takes.
    pub(crate) fn add_implied_line_point_coincidences(&mut self, p: Id<Partition>) -> bool {
        let (unknown, system) = (self.partitions[p].unknown, self.partitions[p].system_dimensions);
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        let mut identicals = HashSet::new();
        let mut points = Vec::new();
        for &g in &nodes {
            let candidate = self.g_nodes[g].fixed == FixedState::FIXED
                && self.geometry(g).kind == GeometryKind::POINT
                && !self.being_dragged_directly(g, false);
            if candidate && !identicals.contains(&g) {
                self.flag_active_identicals(g, &mut identicals);
                points.push(g);
            }
        }
        let view = self.bond_globals().view;
        let positions: Vec<Vec2> = points.iter().map(|&g| self.bond_geometry(g).value(&view)).collect();
        let mut finder = FixedFinder::new();
        let mut lines = HashSet::new();
        let mut result = false;
        for &v in &nodes {
            let line = self.geometry(v).kind == GeometryKind::LINE && self.g_nodes[v].fixed != FixedState::FIXED;
            if !line || lines.contains(&v) {
                continue;
            }
            self.flag_active_identicals(v, &mut lines);
            if self.fixed_set_node(v, None).is_some() {
                continue;
            }
            result |= self.implied_coincidences_of_line(v, system, &mut finder, &points, &positions);
        }
        result
    }

    /// The steps of 0x9f2340 for one line `v` (the decompiled lines 556 to 1168). O(b) for b bonds, plus the searches,
    /// `solve_geometry`, and the query.
    ///
    /// 1. The active bonds of `v` and of its identicals (`store_all_active`, 0x5e85d0) in the pop order of the stack.
    ///    A bond of a dimension (`a_dimension`) or to a node that is not a geometry (0xA703800) goes. The bonds to the
    ///    other geometries come first, then the bonds to the circles (the types 2 and 12), each in the pop order.
    /// 2. The walk of the bonds, until the two branches have a bond. The branch of line 671 (while it has no bond):
    ///    an angle (slot 204) gets the fixed finder on its partner q. The branch of line 747: a d node with one row
    ///    (slot 64) and the effective type DISTANCE (slot 155) gets `fixed_set(q)`, else for a point q
    ///    `find_fixed_in_set(q, 1)`, with a result that is not dragged directly. In each branch, a fixed node f that
    ///    implies the bond ([`Self::implies_bond`]) gives a new d node ([`Self::make_implied_d_node`]), and its first
    ///    bond goes on the stack. Else the bond of the walk goes on the stack. A fixed point of line 747 and its
    ///    identicals get the flag v260.
    /// 3. With the two bonds, `solve_geometry` ([`Self::solve_geometry`]) with the roots of
    ///    [`Self::identical_tangent_roots`]. A solution gives the query of the fixed
    ///    points near the solved line ([`points_near_line`]), in the order of the query. A point c goes with
    ///    `all_coincident_to(v, c)` ([`Self::all_coincident_to`]), with the flag v260, or if
    ///    `DCM2_geometries_coincident(solved, c, L, A)` (0x5c4ab0, [`geometries_coincident`]) is `false`. Then the
    ///    tests of [`Self::implied_point_off_line`], [`Self::valid_intersection_on`], and
    ///    [`Self::implied_point_on_pushed`]. A point that `allowed_implication(v, c)` ([`Self::allowed_implication`])
    ///    accepts gets the COINCIDENT of [`Self::make_line_point_coincident`], and its identicals get the flag v260.
    /// 4. The erase of the d node of line 671, then of line 747 ([`Self::erase_implied_d_node`]).
    ///
    /// The result is `true` if step 3 made a COINCIDENT (the low byte of v276).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::solve_geometry`] and [`Self::make_line_point_coincident`]: task X.6.
    fn implied_coincidences_of_line(
        &mut self,
        v: Id<GNode>,
        system: Id<NodeList<DNode>>,
        finder: &mut FixedFinder,
        points: &[Id<GNode>],
        positions: &[Vec2],
    ) -> bool {
        let mut active = Vec::new();
        self.store_active_bonds(v, None, &mut active);
        let (mut others, mut circles) = (Vec::new(), Vec::new());
        for &h in active.iter().rev() {
            let geometry = self.geometry(self.other_node(h));
            if a_dimension(self.d_nodes[self.bonds[h].d_node].kind) || geometry.is_not_geometry() {
                continue;
            }
            if matches!(geometry.kind.0, 2 | 12) {
                circles.push(h);
            } else {
                others.push(h);
            }
        }
        let mut implied = Implied::default();
        for h in others.into_iter().chain(circles) {
            self.walk_bond(h, system, finder, &mut implied);
            if implied.first.is_some() && implied.second.is_some() {
                break;
            }
        }
        let mut made = false;
        if let (Some(first), Some(second)) = (implied.first, implied.second) {
            let stack: Vec<Id<Bond>> = implied.pushed.iter().rev().copied().collect();
            let (a3, a4) = self.identical_tangent_roots(v, &stack);
            if let Some(solved) = self.solve_geometry(v, [stack[0], stack[1]], a3, a4) {
                let view = self.bond_globals().view;
                let base = solved.line_base_point(&view);
                let direction = solved.line_direction(&view, true, true);
                let tolerance = self.globals.resolutions.linear;
                let candidates = points_near_line(positions, base, direction, tolerance);
                let unit = solved.line_direction(&view, true, true).normalised();
                for c in candidates.into_iter().map(|i| points[i]) {
                    let r = self.globals.resolutions;
                    if self.all_coincident_to(v, c)
                        || implied.flagged.contains(&c)
                        || !geometries_coincident(
                            &solved,
                            &self.bond_geometry(c),
                            r.linear,
                            r.angular,
                            &self.bond_globals(),
                        )
                    {
                        continue;
                    }
                    let position = self.bond_geometry(c).value(&view);
                    if self.implied_point_off_line(v, position, unit)
                        || !self.valid_intersection_on(c, position, v, &solved)
                        || !self.implied_point_on_pushed(v, c, &stack)
                    {
                        continue;
                    }
                    if !self.allowed_implication(v, c) {
                        continue;
                    }
                    self.make_line_point_coincident(v, c, system, [first, second]);
                    self.flag_active_identicals(c, &mut implied.flagged);
                    made = true;
                }
            }
        }
        for d in implied.made.into_iter().flatten() {
            self.erase_implied_d_node(d);
        }
        made
    }

    /// The roots `a3` and `a4` of `solve_geometry` for the stack `stack` (from the top) of the line `v` (the decompiled
    /// lines 832 thru 892 of 0x9f2340). O(k·(n + b)) for k bonds and the walks of the paths.
    ///
    /// The two roots start at 1, and one parity starts at 1 for all the bonds. For the bond k of the stack: a TANGENT
    /// (the type 7) to a circle (the types 2 and 12) on a node n that is not `v` (an identical of the line) gets
    /// `stack_d_nodes_on_path(n, v, 2, stack, flagged, null, false, false)` ([`Self::stack_d_nodes_on_path`]) with a
    /// new stack and a new `DCM2_flagged_nodes`. If the walk finds `v`, each d node of the path with an even circle
    /// root of the chirality 1 (+244, `circle_root(1)`) toggles the parity. Then a parity of 0 gives the root 2 to
    /// `a3` for k = 0, else to `a4`.
    fn identical_tangent_roots(&self, v: Id<GNode>, stack: &[Id<Bond>]) -> (i32, i32) {
        let (mut a3, mut a4) = (1, 1);
        let mut parity = true;
        for (k, &h) in stack.iter().enumerate() {
            let tangent = self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::TANGENT;
            let n = self.bonds[h].g_node;
            if !tangent || !matches!(self.geometry(self.other_node(h)).kind.0, 2 | 12) || n == v {
                continue;
            }
            let walk = crate::system::midpoint::PathWalk {
                target: v,
                bond_type: 2,
                a6: false,
                a7: false,
            };
            let (mut path, mut flagged) = (Vec::new(), HashSet::new());
            if !self.stack_d_nodes_on_path(n, walk, &mut path, &mut flagged, None) {
                continue;
            }
            for d in path.iter().rev() {
                if self.d_nodes[*d].circle_roots[1] & 1 == 0 {
                    parity = !parity;
                }
            }
            if !parity {
                if k == 0 {
                    a3 = 2;
                } else {
                    a4 = 2;
                }
            }
        }
        (a3, a4)
    }

    /// The loop of the active bonds of the line `v` for one candidate point (the decompiled lines 1110 thru 1153):
    /// `true` if a bond rejects the point at `position`. O(b) for b bonds, plus the searches.
    ///
    /// `store_all_active(v)` gives the bonds, from the top. A bond whose d node has one row (slot 64) and the effective
    /// type DISTANCE (slot 155), to a point q, gets `find_fixed_in_set(q, 1)` with a new flag. A fixed node f that is
    /// not dragged directly, with its position F (slot 169) at L or more from `position`, rejects the point if
    /// `|D3U_normalise(F − position) × unit| > A`. `unit` is the unit direction of the solved line, L and A the
    /// resolutions of the manager globals (+88 and +96).
    fn implied_point_off_line(&self, v: Id<GNode>, position: Vec2, unit: Vec2) -> bool {
        let mut active = Vec::new();
        self.store_active_bonds(v, None, &mut active);
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        active.iter().rev().any(|&h| {
            let d = self.bonds[h].d_node;
            if self.d_rows(d) != 1 || self.d_effective_type(d) != ConstraintKind::DISTANCE {
                return false;
            }
            let q = self.other_node(h);
            if self.geometry(q).kind != GeometryKind::POINT {
                return false;
            }
            let Some(f) = self.find_fixed_in_set_of(q, CONCENTRIC_BONDS, &mut Vec::new()) else {
                return false;
            };
            if self.being_dragged_directly(f, false) {
                return false;
            }
            let at = self.bond_geometry(f).value(&view);
            // The decompiled test is `L <= length`, thus a NaN length does not reject the point.
            let far = r.linear <= (at - position).length();
            if !far {
                return false;
            }
            let towards = (at - position).normalised();
            towards.cross(unit).abs() > r.angular
        })
    }

    /// `DCM2_g_node_util::valid_intersection_point(c, v, solved)` (0x604500) with the copy geometry `solved` of the
    /// line `v`: `false` if an active COINCIDENT of the point `c` (`store_all_active(6)`, from the top) goes to a fixed
    /// line o, not in the identity class (+144, more than 0) of `v`, that intersects `solved` more than L from
    /// `position` (slot 50 of `c`). `DCM2_lines_intersect(solved, o)` reads the base point and then the direction of
    /// each line. O(b).
    fn valid_intersection_on(&self, c: Id<GNode>, position: Vec2, v: Id<GNode>, solved: &BondGeometry) -> bool {
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let class = self.g_nodes[v].identity_class;
        self.active_stack(c, ConstraintKind::COINCIDENT).into_iter().all(|h| {
            let o = self.other_node(h);
            if self.geometry(o).kind != GeometryKind::LINE
                || self.g_nodes[o].fixed != FixedState::FIXED
                || (class > 0 && self.g_nodes[o].identity_class == class)
            {
                return true;
            }
            let other = self.bond_geometry(o);
            !lines_intersect(solved, &other, &view).is_some_and(|x| (x - position).length() > linear)
        })
    }

    /// The test of the decompiled lines 998 thru 1031 for the candidate point `c` on the line `v`, with the stack of
    /// the two implied bonds `stack` (the top first): `false` if the point is not at a valid distance. O(b).
    ///
    /// The other node C of the top bond must be a circle (the types 2 and 12) with `coincident_to(C, c)`, and the
    /// vector w = `c − centre(C)` (slots 50 and 53) must have the length L or more. Else the result is `true`. Then
    /// the other node B of the second bond: if `v` and B are parallel (the class +148), `|w · d| <= L`, and if they
    /// are perpendicular, `|w × d| <= L`, with d the direction of B (slot 172).
    fn implied_point_on_pushed(&self, v: Id<GNode>, c: Id<GNode>, stack: &[Id<Bond>]) -> bool {
        let Some(&top) = stack.first().filter(|_| stack.len() > 1) else {
            return true;
        };
        let circle = self.other_node(top);
        if !matches!(self.geometry(circle).kind.0, 2 | 12) || !self.coincident_to(circle, c) {
            return true;
        }
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let w = self.bond_geometry(c).value(&view) - self.bond_geometry(circle).value(&view);
        if w.length() < linear {
            return true;
        }
        let b = self.other_node(stack[1]);
        let parallel = self.g_parallel(v, b);
        let perpendicular = !parallel && self.g_perpendicular(v, b);
        let d = self.bond_geometry(b).direction(&view);
        (!parallel || w.dot(d).abs() <= linear) && (!perpendicular || w.cross(d).abs() <= linear)
    }

    /// The make of the decompiled lines 1033 thru 1098: the COINCIDENT between the line `v` and the point `c`, at the
    /// head of the list `system`. O(1), plus the paths and the type classes.
    ///
    /// 1. With `collect_constraint_loops(0)`, a `DCM2_constraint_loop` ("DCM2_add_implied_line_point_coincidences")
    ///    gets, for the bond h1 of the fixed line F1 and the bond h2 of the fixed geometry F2: `add_path(v, node of
    ///    h1, 1)`, `add` of the d node of h1, `add_path(partner of h1, F1, 1)`, `add_path(v, node of h2, 1024)`,
    ///    `add` of the d node of h2, and `add_path(partner of h2, F2, g_comp_rigid(partner))`.
    /// 2. `DCM2_g_node::make_constraint(c, COINCIDENT, list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    ///    (0x5f0ff0): the d node constructor, slot 39, and slot 51 (`initialise(0, true, false)`) with slot 52, slot
    ///    258 (`set_alignment`), and slot 210 (`update_type_classes(true, true)`).
    /// 3. `add_implied` of the new d node and `loop_complete`.
    ///
    /// # Panics
    ///
    /// For a new d node that counts as alignment specified (`process_new_constraint`, task X.6), and for a new d
    /// node with the identity bit, which a line and a point cannot give.
    fn make_line_point_coincident(
        &mut self,
        v: Id<GNode>,
        c: Id<GNode>,
        system: Id<NodeList<DNode>>,
        [(h1, f1), (h2, f2)]: [(Id<Bond>, Id<GNode>); 2],
    ) {
        let p = self.partition_of(v);
        let steps = self.collect_constraint_loops(p, 0).then(|| {
            let (q1, q2) = (self.other_node(h1), self.other_node(h2));
            let rigid = GComp::of_kind(self.geometry(q2).kind).rigid();
            self.add_path_steps(vec![
                CircleLoopStep::Path(v, self.bonds[h1].g_node, GComp::DIRECTION),
                CircleLoopStep::Add(self.bonds[h1].d_node),
                CircleLoopStep::Path(q1, f1, GComp::DIRECTION),
                CircleLoopStep::Path(v, self.bonds[h2].g_node, GComp::LINE_OFFSET),
                CircleLoopStep::Add(self.bonds[h2].d_node),
                CircleLoopStep::Path(q2, f2, rigid),
            ])
        });
        let d = self.make_unpruned_constraint(v, c, ConstraintKind::COINCIDENT, system);
        self.set_alignment(d);
        assert!(
            !self.count_as_alignment_specified(d),
            "process_new_constraint (0x85d640) of the COINCIDENT of DCM2_add_implied_line_point_coincidences \
             (0x9f2340) comes with task X.6"
        );
        self.update_type_classes_of_new_d(p, d);
        assert!(
            self.d_nodes[d].flags & D_IDENTITY == 0,
            "the identity bit of a COINCIDENT between a line and a point is not possible"
        );
        if let Some(steps) = steps {
            let record = IdenticalCircleLoop { steps, implied: d };
            self.partitions[p].plan.implied_coincidence_loops.push(record);
        }
    }

    /// One bond `h` of the walk of 0x9f2340 (the decompiled lines 640 to 794). O(b) for b bonds of the searches.
    fn walk_bond(&mut self, h: Id<Bond>, system: Id<NodeList<DNode>>, finder: &mut FixedFinder, implied: &mut Implied) {
        let d = self.bonds[h].d_node;
        let q = self.other_node(h);
        if implied.first.is_none() && self.d_angle(d) {
            if let Some(f) = self.find_from(finder, q) {
                self.push_implied(h, f, system, implied, 0);
                implied.first = Some((h, f));
                return;
            }
        }
        if self.d_rows(d) != 1 || self.d_effective_type(d) != ConstraintKind::DISTANCE {
            return;
        }
        let not_dragged = |s: &Self, f: Id<GNode>| !s.being_dragged_directly(f, false);
        let mut found = self.fixed_set_node(q, None).filter(|&f| not_dragged(self, f));
        if found.is_none() && self.geometry(q).kind == GeometryKind::POINT {
            found = self
                .find_fixed_in_set_of(q, CONCENTRIC_BONDS, &mut Vec::new())
                .filter(|&f| not_dragged(self, f));
        }
        let Some(f) = found else {
            return;
        };
        if implied.second.is_none() {
            self.push_implied(h, f, system, implied, 1);
            implied.second = Some((h, f));
        }
        if self.geometry(f).kind == GeometryKind::POINT {
            self.flag_active_identicals(f, &mut implied.flagged);
        }
    }

    /// The push of one branch of the walk: the first bond of a new d node between the node of `h` and `f` if `f`
    /// implies the bond, else `h`. The new d node goes into the entry `slot` of [`Implied::made`]. O(1), plus the
    /// type classes.
    fn push_implied(
        &mut self,
        h: Id<Bond>,
        f: Id<GNode>,
        system: Id<NodeList<DNode>>,
        implied: &mut Implied,
        slot: usize,
    ) {
        let q = self.other_node(h);
        if self.implies_bond(q, f) {
            let d = self.make_implied_d_node(h, f, system);
            implied.made[slot] = Some(d);
            implied.pushed.push(self.d_nodes[d].bonds[0]);
        } else {
            implied.pushed.push(h);
        }
    }

    /// The test of the decompiled lines 657 to 661 and 733 to 737: `true` if the fixed node `f` is not the partner
    /// `q`, has the type of `q`, has the identity class (+144) of `q` (more than 0), and its geometry has no slot 84
    /// (`requires_parameter`). O(1).
    ///
    /// `DCM2_geometry::requires_parameter` (0x770540) gives `true` for the types of the mask 0x340070, else slot 108
    /// or slot 109 (`parametric_lower_extension` and `parametric_upper_extension`) must not be null. A point, a line,
    /// and a circle (the type 2) have the base slots of `DCM2_geometry`, which give null (the vtable of `DCM2_circle`
    /// measured with `gdb`).
    ///
    /// # Panics
    ///
    /// For a geometry `f` that is not a point, a line, or a circle (the type 2): slot 84 of the other types is not read
    /// (task X.6).
    fn implies_bond(&self, q: Id<GNode>, f: Id<GNode>) -> bool {
        let class = self.g_nodes[q].identity_class;
        let kind = self.geometry(f).kind;
        if q == f || kind != self.geometry(q).kind || class <= 0 || class != self.g_nodes[f].identity_class {
            return false;
        }
        assert!(
            matches!(kind, GeometryKind::POINT | GeometryKind::LINE | GeometryKind::CIRCLE),
            "slot 84 of the geometry type {} in DCM2_add_implied_line_point_coincidences (0x9f2340) comes with task \
             X.6",
            kind.0
        );
        true
    }

    /// The new d node of the decompiled lines 667 to 697 and 743 to 773: a d node of the type of the d node of `h`
    /// between the node of `h` and `f`, at the head of `list`. O(1), plus the type classes.
    ///
    /// 1. The d node constructor (0x405980) with no dimension: [`Self::construct_plain_d_node`], with the next
    ///    creation number. Then slot 39 (`just_constructed`).
    /// 2. The dimension data of the new node has no `DCM2_dimension` (+136), thus `set_value` does not occur.
    /// 3. Slot 51 (`initialise(true, true, false)`, 0x414740): the flag word and slot 52 (`activate`,
    ///    [`Self::initialise_new_d_node`]), slot 258 (`set_alignment`), and slot 210 (`update_type_classes(true,
    ///    true)`, [`Self::update_type_classes_of_new_d`]). `DCM2_v_node::initialise(true)` (0xb85c00) resets the roots
    ///    that step 4 writes. `process_new_constraint` (0x85d640) acts only for a d node that counts as alignment
    ///    specified, which a new d node with no alignment is not.
    /// 4. `DCM2_dm_copy_root_values(old, new, +138)` (0x2b6ec0): the roots 0 and 1 of the data of the d node of `h`
    ///    go to the new data with `set_root`.
    fn make_implied_d_node(&mut self, h: Id<Bond>, f: Id<GNode>, list: Id<NodeList<DNode>>) -> Id<DNode> {
        let old = self.bonds[h].d_node;
        let (g, kind) = (self.bonds[h].g_node, self.d_nodes[old].kind);
        let d = self.construct_plain_d_node(g, f, kind, list);
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.set_alignment(d);
        let p = self.partition_of_d(d);
        self.update_type_classes_of_new_d(p, d);
        let (r0, r1) = (self.d_nodes[old].data.root(0), self.d_nodes[old].data.root(1));
        let writes = self.globals.root_writes;
        let data = &mut self.d_nodes[d].data;
        data.set_root(r0, writes, 0);
        data.set_root(r1, writes, 1);
        d
    }

    /// Slot 21 of a d node of [`Self::make_implied_d_node`]: `DCM2_d_node::erase` (0x414e70). O(b) in the bond items.
    ///
    /// The erase of each bond (`DCM2_h_node::erase`, 0x61e200) deletes its `DCM2_h_type_class_data` (+72): the
    /// destructor (0x61e770) erases the bond item of each tt (`DCM2_tc_h_node::erase`, 0xb3d520). The original erases
    /// the second bond first. Then [`Self::erase_d_node`]. A d node of the system dimension list sends no callback,
    /// and the counts of the global data do not change.
    fn erase_implied_d_node(&mut self, d: Id<DNode>) {
        let [first, second] = self.d_nodes[d].bonds;
        for h in [second, first] {
            self.erase_bond_items(h);
        }
        self.erase_d_node(d);
    }

    /// `DCM2_tc_h_node::erase` (0xb3d520) of each bond item of the bond `h`: the item leaves the item list of its
    /// class (an active item also decreases the active count), the partner item loses its partner link, and the bond
    /// loses its item and its component. O(b) for b items of the class.
    pub(crate) fn erase_bond_items(&mut self, h: Id<Bond>) {
        for tt in 0..3 {
            let Some(item) = self.type_classes.bond_items.remove(&(h, tt)) else {
                continue;
            };
            let Some(x) = self.type_classes.items.remove(item) else {
                continue;
            };
            if let Some(c) = self.type_classes.classes.get_mut(x.class) {
                c.items.retain(|&y| y != item);
                if !x.passive {
                    c.active_items -= 1;
                }
            }
            if let Some(partner) = x.partner.and_then(|y| self.type_classes.items.get_mut(y)) {
                partner.partner = None;
            }
        }
        self.type_classes.bond_comps.remove(&h);
    }

    /// `solve_geometry(g, stack, a3, a4, copy)` (0x9eabd0) for a line `g` and a stack of two bonds (`stack[0]` is the
    /// top). The result is the copy geometry of `g` after the solution, or `None` if the root is −1. O(b) in the
    /// bonds of the nodes, with the root and the compute.
    ///
    /// The caller always gives two bonds, thus the paths of one bond (`DCM2_set_g_root`) and of three bonds
    /// (`DCM2_set_g_g_g_root`) do not occur.
    ///
    /// 1. The copy (`reset_original`, 0x5bc390): the cached value of `g` with the identity slots.
    /// 2. The node of each bond (h +8, +24) saves its transform (`DCM2_geometry::transform`) and moves onto the copy
    ///    (`DCM2_gm_make_identical(node, copy, a3 or a4, false)`, [`Self::gm_make_identical_aligned_to`]).
    /// 3. Each partner that is a geometry saves its transform. Then [`Self::solve_support`] of each partner.
    /// 4. `DCM2_set_g_g_root(1, h1, h2, false, g, null)`: [`Self::rigid_set_g_g_root`]. A root that is not −1 gives
    ///    `DCM2_set_g_g_compute(1, h1, h2, root, false, false, g, T)`: [`Self::rigid_set_g_g_compute`]. The original
    ///    writes the compute status into the root variable, and the status is never −1.
    /// 5. The saved transforms go back (`dcm_set_transform_for_drag`). Slot 17 of the dimension data of each bond
    ///    (`reset_help_points(false, false)`, 0x37fe20) on its two ends.
    /// 6. A root that is not −1: T moves the copy (`DCM2_gm_transform`), and the result is the copy.
    ///
    /// # Panics
    ///
    /// For a geometry that is not a line (the set type 2 of a circle), for a state with a composed transform, and for
    /// the panics of the root, the compute, and [`Self::solve_support`].
    fn solve_geometry(
        &mut self,
        g: Id<GNode>,
        stack: [Id<Bond>; 2],
        a3: i32,
        a4: i32,
    ) -> Option<BondGeometry<'static>> {
        assert!(
            self.geometry(g).kind == GeometryKind::LINE,
            "solve_geometry (0x9eabd0) of the geometry type {} comes with task X.6",
            self.geometry(g).kind.0
        );
        let state = self.globals.apply_state;
        assert!(
            PLAIN_STATES.contains(&state.0),
            "solve_geometry (0x9eabd0) in the apply-transforms state {} comes with task X.6",
            state.0
        );
        let k = state.slot();
        let value = self
            .cached_value(g)
            .expect("a line of the unknown list has a cached value");
        let mut copy = BondGeometry {
            kind: GeometryKind::LINE,
            value,
            slots: TransformSlots::default(),
            copy: true,
            frustum: None,
            spline: None,
            offset: None,
            conic: None,
            parametric: None,
            copy_parametric: None,
            identity: None,
        };
        let [h1, h2] = stack;
        let (n1, n2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let saved_nodes = [n1, n2].map(|n| (n, self.geometry(n).slots.slots[k]));
        self.gm_make_identical_aligned_to(n1, &copy, a3);
        self.gm_make_identical_aligned_to(n2, &copy, a4);
        let (p1, p2) = (self.other_node(h1), self.other_node(h2));
        let saved_partners: Vec<_> = [p1, p2]
            .into_iter()
            .filter(|&n| !self.geometry(n).is_not_geometry())
            .map(|n| (n, self.geometry(n).slots.slots[k]))
            .collect();
        self.solve_support(p1, n1, self.bonds[h1].d_node);
        self.solve_support(p2, n2, self.bonds[h2].d_node);
        let root = self.rigid_set_g_g_root(h1, h2, false);
        let mut t = Transform2d::IDENTITY;
        if root != -1 {
            self.rigid_set_g_g_compute(h1, h2, root, false, false, &mut t);
        }
        for (n, slot) in saved_nodes.into_iter().chain(saved_partners) {
            self.geometry_mut(n).slots.slots[k] = slot;
        }
        for h in stack {
            let d = self.bonds[h].d_node;
            for end in 0..2 {
                self.reset_end_help_points(VNode::D(d), end, false, false);
            }
        }
        if root == -1 {
            return None;
        }
        let view = self.bond_globals().view;
        copy.apply_transform(&t, &view);
        Some(copy)
    }

    /// `solve_support(partner, node, d)` (0x9ea620): a partner that is not fixed moves to its fixed position, for the
    /// root of `solve_geometry`. O(b) for b bonds of the searches.
    ///
    /// 1. A fixed partner (+140 is 0) or a partner that is not a geometry: no change.
    /// 2. `fixed_set(partner)`: `DCM2_gm_make_identical(partner, fixed)` ([`Self::gm_make_identical`]).
    /// 3. With `node` flagged: `find_fixed_in_set(partner, CSWTCH_2401[type])`. The bond type 1 (a point) gives
    ///    `DCM2_gm_make_concentric(partner, f)` ([`Self::gm_make_concentric`]), and the bond type 2 gives
    ///    `DCM2_gm_make_identical`.
    /// 4. A d node with the property bit 3 (a PARALLEL or a PERPENDICULAR): `find_fixed_in_set(partner, i_am(d))` with
    ///    `node` flagged (line 89), else with no flag (line 110). A fixed line f perpendicular to the partner gives
    ///    `DCM2_gm_make_perpendicular(partner, f)` (0x5c6b10): [`Self::t_make_perpendicular`] from the identity and slot
    ///    38. A parallel f (`DCM2_g_node::parallel`) gives `DCM2_gm_make_parallel(partner, f)` (0x5c6900):
    ///    [`Self::t_make_parallel`] with [`ParallelMode::Nearest`] from the identity and slot 38. Measured in
    ///    `x2_fixed_direction`: line 110 and the parallel (0x9eabbc).
    ///
    /// # Panics
    ///
    /// For the path of the symmetry star of a point partner of a line (the decompiled lines 125 to 179): task X.6.
    fn solve_support(&mut self, partner: Id<GNode>, node: Id<GNode>, d: Id<DNode>) {
        if self.g_nodes[partner].fixed == FixedState::FIXED || self.geometry(partner).is_not_geometry() {
            return;
        }
        if let Some(f) = self.fixed_set_node(partner, None) {
            self.gm_make_identical(partner, f);
            return;
        }
        let kind = self.geometry(partner).kind;
        let bonds = usize::try_from(kind.0)
            .ok()
            .and_then(|t| FIXED_IN_SET_BONDS.get(t).copied());
        if let Some(bonds) = bonds
            && let Some(f) = self.find_fixed_in_set_of(partner, bonds, &mut vec![node])
        {
            if bonds == 1 {
                self.gm_make_concentric(partner, f);
            } else {
                self.gm_make_identical(partner, f);
            }
            return;
        }
        if self.d_nodes[d].properties & (1 << ANGULAR_BONDS) != 0 {
            let bonds = self.i_am(d);
            let found = self
                .find_fixed_in_set_of(partner, bonds, &mut vec![node])
                .or_else(|| self.find_fixed_in_set_of(partner, bonds, &mut Vec::new()));
            if let Some(f) = found {
                let mut t = Transform2d::IDENTITY;
                if self.perpendicular(f, partner) {
                    self.t_make_perpendicular(partner, f, None, &mut t);
                    self.gm_transform(partner, &t);
                } else if self.same_parallel_class(f, partner) {
                    self.t_make_parallel(partner, f, ParallelMode::Nearest, &mut t);
                    self.gm_transform(partner, &t);
                }
                return;
            }
        }
        assert!(
            self.geometry(node).kind != GeometryKind::LINE || kind != GeometryKind::POINT,
            "the symmetry star path of solve_support (0x9ea620) comes with task X.6"
        );
    }

    /// `DCM2_d_node::i_am()` (0x4031b0): the bond type of a d node. An identity (bit 0 of +296) gives 2, a CONCENTRIC 1,
    /// a PARALLEL or a PERPENDICULAR 3, an EQUAL_RADIUS 4, the types 44 and 45 give 5 and 6, a DISTANCE of two lines 0,
    /// the type 72 gives 7, and the other types 8. The same code is at 0x4066a0. O(1).
    pub(crate) fn i_am(&self, d: Id<DNode>) -> u32 {
        let node = &self.d_nodes[d];
        if node.flags & D_IDENTITY != 0 {
            return 2;
        }
        let [h1, h2] = node.bonds;
        let lines = [h1, h2].map(|h| self.geometry(self.bonds[h].g_node).kind == GeometryKind::LINE);
        match node.kind.0 {
            2 => 1,
            4 | 5 => 3,
            12 => 4,
            44 => 5,
            45 => 6,
            0 if lines == [true, true] => 0,
            72 => 7,
            _ => 8,
        }
    }

    /// `DCM2_g_node::find_fixed_in_set(bond_type, flag)` (0x5f3da0) for each bond type: a fixed node (+140 is 0) that
    /// the active bonds with the property bit `bonds` (+284) join to `g`. The nodes of `flagged` give `None`. O(n + b)
    /// for the walk.
    ///
    /// A fixed node gives itself. Else the node gets the flag, and the walk reads the active bonds from the head (the
    /// active count +16). The first partner with a result gives the result. The flag goes at the return. For the bond
    /// type 3, the original then walks `offset_base` (slot 13 of the node data, the node itself in the slice, which
    /// has the flag) and the offset list +192 (empty in the slice), thus that walk finds no node.
    fn find_fixed_in_set_of(&self, g: Id<GNode>, bonds: u32, flagged: &mut Vec<Id<GNode>>) -> Option<Id<GNode>> {
        if flagged.contains(&g) {
            return None;
        }
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return Some(g);
        }
        flagged.push(g);
        let found = self.active_bonds(g).into_iter().find_map(|h| {
            let properties = self.d_nodes[self.bonds[h].d_node].properties;
            if (properties >> bonds) & 1 == 0 {
                return None;
            }
            self.find_fixed_in_set_of(self.other_node(h), bonds, flagged)
        });
        flagged.pop();
        found
    }

    /// `DCM2_fixed_finder::find_from(q)` (0x4c26a0) of the bond type 3: the cached result of the creation number of
    /// `q`, else `update_cache_from(q)` (0x4c22e0). O(n + b) for the walk of a new search, O(1) for a cached result.
    ///
    /// `update_cache_from` puts `q` into the list of the search with a new flag. A fixed `q` (+140 is 0) gives itself.
    /// Else the walk of the bonds of `q` ([`Self::fixed_finder_bonds`]) gives the first result of
    /// `recursive_search` (0x4c2120). The result goes into the results array if it is not there, and each node of the
    /// list of the search gets the index of the result in the cache.
    ///
    /// # Panics
    ///
    /// For a node that is not a geometry: slot 310 of `DCM2_g_node::creation_number` is not ported.
    fn find_from(&self, finder: &mut FixedFinder, q: Id<GNode>) -> Option<Id<GNode>> {
        let key = |s: &Self, g: Id<GNode>| {
            s.creation_number(g)
                .unwrap_or_else(|e| panic!("DCM2_fixed_finder::find_from (0x4c26a0) stops at {e}"))
        };
        if let Some(&i) = finder.cache.get(&key(self, q)) {
            return finder.results[i];
        }
        let mut visited = vec![q];
        let mut flagged = HashSet::from([q]);
        let result = if self.g_nodes[q].fixed == FixedState::FIXED {
            Some(q)
        } else {
            self.fixed_finder_bonds(q, &mut flagged, &mut visited)
        };
        let i = finder.results.iter().position(|&r| r == result).unwrap_or_else(|| {
            finder.results.push(result);
            finder.results.len() - 1
        });
        for g in visited {
            finder.cache.insert(key(self, g), i);
        }
        result
    }

    /// The walk of the bonds of `g` in `update_cache_from` (0x4c22e0) and `recursive_search` (0x4c2120): the bonds
    /// from the head with the indices 0 to the active count (+16), thus also the first bond after the active bonds.
    /// A bond with the property bit 3 (+284) gives `recursive_search` of its partner. O(n + b) for the walk.
    ///
    /// `recursive_search(g)`: a flagged node gives `None`. Else the node goes into the list of the search and gets the
    /// flag, a fixed node gives itself, and the other nodes walk their bonds. The flags stay until the end of the
    /// search.
    fn fixed_finder_bonds(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        visited: &mut Vec<Id<GNode>>,
    ) -> Option<Id<GNode>> {
        let Ok(count) = usize::try_from(self.g_nodes[g].bond_counts.0[0]) else {
            return None;
        };
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        for h in bonds.into_iter().take(count + 1) {
            if (self.d_nodes[self.bonds[h].d_node].properties >> ANGULAR_BONDS) & 1 == 0 {
                continue;
            }
            let partner = self.other_node(h);
            if !flagged.insert(partner) {
                continue;
            }
            visited.push(partner);
            let found = if self.g_nodes[partner].fixed == FixedState::FIXED {
                Some(partner)
            } else {
                self.fixed_finder_bonds(partner, flagged, visited)
            };
            if found.is_some() {
                return found;
            }
        }
        None
    }
}

/// `D3U_kdtree::find_nearest(base, direction, tolerance, out)` (0xb6f290) on the points `positions`: the index of each
/// point p with |(p − base) × direction| not more than `tolerance`, in the order of the values. O(m log m) for m points.
///
/// The value of a point is `D3U_vec2::operator*` (0xb5f1a0, the call at 0xb6f4fd) of `w = p − base`
/// (`operator-`, 0xb5f0d0) and the direction: the cross product `w.x * d.y − w.y * d.x` ([`Vec2::cross`]). For a unit
/// direction, it is the signed distance of p from the line, thus the query keeps the points near the line. The test of
/// a point is `andpd` with the abs mask, then `comisd tolerance, |v|` with `jb` (0xb6f514): a NaN value does not go.
///
/// The tree only skips the boxes whose four corners (the same cross product) are all more than `tolerance` on one
/// side of the line. The port reads all the points. The original sorts the result by the values (`sort`, more than
/// one point). The order of equal values is not measured, and the caller reads each result with no order dependence.
fn points_near_line(positions: &[Vec2], base: Vec2, direction: Vec2, tolerance: f64) -> Vec<usize> {
    let mut found: Vec<(usize, f64)> = positions
        .iter()
        .enumerate()
        .filter_map(|(i, &p)| {
            let value = (p - base).cross(direction).abs();
            (!jb(tolerance, value)).then_some((i, value))
        })
        .collect();
    found.sort_by(|a, b| a.1.total_cmp(&b.1));
    found.into_iter().map(|(i, _)| i).collect()
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the geometries `shapes` (application pointers 1, 2, …) and the dimensions `dims` (application
    /// pointer, type, and the indices of the two geometries, application pointers 10, 11, …). Return the system and
    /// the g nodes.
    fn model(shapes: &[Shape], dims: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (a, &shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        for (a, &(kind, _, _)) in (10..).zip(dims) {
            app.dimensions.insert(a, (kind, 0.0));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        for (a, &(_, i, j)) in (10..).zip(dims) {
            s.add_d(AppPtr::from_addr(a), g[i], g[j]).expect("a dimension");
        }
        (s, g)
    }

    /// The query of 0xb6f290 keeps the points near the line, not the points near the perpendicular through the base.
    /// The values come from `operator*` (0xb5f1a0): (p − base).x · d.y − (p − base).y · d.x.
    #[test]
    fn the_query_keeps_the_points_near_the_line_in_the_order_of_their_values() {
        // The line through (1, 2) with the direction (1, 0). Each cross product is exact: −(p.y − 2), thus −0.25,
        // 1, 0.125, and −0.5.
        let positions = [
            Vec2::new(3.0, 2.25),
            Vec2::new(1.0, 1.0),
            Vec2::new(-4.0, 1.875),
            Vec2::new(1.0, 2.5),
        ];
        let base = Vec2::new(1.0, 2.0);
        let x = Vec2::new(1.0, 0.0);
        // A value equal to the tolerance goes (`jb` is not taken), and the abs mask removes the sign.
        assert_eq!(points_near_line(&positions, base, x, 0.25), vec![2, 0]);
        assert_eq!(points_near_line(&positions, base, x, 0.5), vec![2, 0, 3]);
        // The points on the perpendicular through the base, far from the line, do not go.
        assert!(points_near_line(&[Vec2::new(1.0, 9.0), Vec2::new(1.0, -5.0)], base, x, 0.5).is_empty());
        // The operand order of 0xb5f1a0: (2, 3) × (0.5, 0.25) is 2 · 0.25 − 3 · 0.5 = −1. The dot product gives 1.75.
        let d = Vec2::new(0.5, 0.25);
        assert_eq!(points_near_line(&[Vec2::new(2.0, 3.0)], Vec2::ZERO, d, 1.0), vec![0]);
        assert!(points_near_line(&[Vec2::new(2.0, 3.0)], Vec2::ZERO, d, 0.5).is_empty());
        assert!(points_near_line(&[Vec2::new(f64::NAN, 0.0)], Vec2::ZERO, x, 1.0).is_empty());
    }

    #[test]
    fn the_fixed_finder_follows_the_angular_bonds_and_caches_each_node_of_the_search() {
        let lines = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, 2.0], [0.0, 1.0]),
            Shape::Line([0.0, 3.0], [1.0, 0.0]),
        ];
        let dims = [(DType::Parallel, 1, 0), (DType::Perpendicular, 2, 1)];
        let (mut s, g) = model(&lines, &dims);
        s.fix(g[0]);
        let mut finder = FixedFinder::new();
        assert_eq!(s.find_from(&mut finder, g[2]), Some(g[0]));
        // The search from the line 2 reached the lines 1 and 0, thus their results come from the cache.
        assert_eq!(finder.cache.len(), 3);
        assert_eq!(s.find_from(&mut finder, g[1]), Some(g[0]));
        assert_eq!(finder.results, vec![None, Some(g[0])]);
        assert_eq!(s.find_from(&mut finder, g[3]), None);
        assert_eq!(finder.results.len(), 2, "the null result has the index 0");
    }

    #[test]
    fn find_fixed_in_set_follows_one_bond_type_and_ignores_the_flagged_nodes() {
        let lines = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, 2.0], [1.0, 0.0]),
        ];
        let dims = [(DType::Parallel, 1, 0), (DType::Parallel, 2, 1)];
        let (mut s, g) = model(&lines, &dims);
        s.fix(g[0]);
        assert_eq!(s.find_fixed_in_set_of(g[2], ANGULAR_BONDS, &mut Vec::new()), Some(g[0]));
        assert_eq!(s.find_fixed_in_set_of(g[2], ANGULAR_BONDS, &mut vec![g[1]]), None);
        assert_eq!(s.find_fixed_in_set_of(g[2], CONCENTRIC_BONDS, &mut Vec::new()), None);
        let d = s.bonds[s.active_bonds(g[1])[0]].d_node;
        assert_eq!(s.i_am(d), ANGULAR_BONDS);
    }

    /// The model of the first path of `l6_oracle_position`: the free line 0 through (0, 0) with the direction (1, 0),
    /// the free point 1 at (2, 0) on the line, and the fixed point 2 at (2, 0) in the identity class of the point 1.
    /// Return the system, its partition, and the g nodes.
    fn line_with_an_implied_point() -> (System<TestApp>, Id<Partition>, Vec<Id<GNode>>) {
        let shapes = [
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([2.0, 0.0]),
            Shape::Point([2.0, 0.0]),
        ];
        let dims = [(DType::Coincident, 1, 0), (DType::Coincident, 1, 2)];
        let (mut s, g) = model(&shapes, &dims);
        s.fix(g[2]);
        s.partition();
        let p = s.partition_of(g[0]);
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        (s, p, g)
    }

    #[test]
    fn an_implied_coincident_takes_a_creation_number_and_goes_in_the_same_call() {
        let (mut s, p, g) = line_with_an_implied_point();
        let system = s.partitions[p].system_dimensions;
        let before = nodes_of(&s.d_nodes, &s.d_lists, system);
        let bonds = g.iter().map(|&x| s.g_nodes[x].bond_counts).collect::<Vec<_>>();
        let counter = s.globals.node_counter;
        assert!(!s.add_implied_line_point_coincidences(p));
        assert_eq!(s.globals.node_counter, counter + 1);
        assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, system), before);
        assert_eq!(g.iter().map(|&x| s.g_nodes[x].bond_counts).collect::<Vec<_>>(), bonds);
    }

    #[test]
    fn a_point_of_another_identity_class_implies_no_coincident() {
        let (mut s, p, _) = line_with_an_implied_point();
        let g = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        for x in g {
            s.g_nodes[x].identity_class = 0;
        }
        let counter = s.globals.node_counter;
        assert!(!s.add_implied_line_point_coincidences(p));
        assert_eq!(s.globals.node_counter, counter);
    }

    #[test]
    fn a_second_bond_solves_the_line_and_restores_the_transforms() {
        let (mut s, _, g) = line_with_an_implied_point();
        // The fixed line 3 through (0, 0) with the direction (1, 0), PARALLEL to the line 0.
        s.app.shapes.insert(4, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(20, (DType::Parallel, 0.0));
        let f = s.add_g(AppPtr::from_addr(4)).expect("a line");
        s.add_d(AppPtr::from_addr(20), g[0], f).expect("a parallel");
        s.fix(f);
        s.partition();
        let p = s.partition_of(g[0]);
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        let k = s.globals.apply_state.slot();
        let slots = [g[0], f].map(|x| s.geometry(x).slots.slots[k]);
        let counter = s.globals.node_counter;
        assert!(!s.add_implied_line_point_coincidences(p));
        assert_eq!(s.globals.node_counter, counter + 1);
        assert_eq!([g[0], f].map(|x| s.geometry(x).slots.slots[k]), slots);
        assert!(s.type_classes.bond_items.is_empty());
    }
}
